#include <voxengine/tree/view/spatial_tree.h>
#include <voxengine/tree/view/tree_read_view.h>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
void Check(bool value, const char* message) {
  if (!value) throw std::runtime_error(message);
}

void Heights() {
  veng::TreeTopology<4> tree;
  const auto leaf = tree.CreateLeaf();
  const auto other = tree.CreateLeaf();
  std::array<veng::NodeHandle, 4> children; children.fill(leaf);
  const auto parent = tree.BuildInternal(children);
  tree.SetRootDirect(parent);
  Check(tree.AttachChild(parent, 0, leaf) == parent, "idempotent attach changed identity");
  Check(tree.GetNodeLevel(leaf) == 0 && tree.GetNodeLevel(parent) == 1,
        "attach mixed spatial depth with subtree height");
  const auto lower = tree.AttachChild(parent, 0, other);
  Check(tree.GetNodeLevel(other) == 0 && tree.GetNodeLevel(lower) == 1,
        "new child height changed");
  children.fill(parent);
  const auto tall = tree.BuildInternalAtHeight(veng::TopoNode<4>(children), 2);
  tree.SetRootDirect(tall);
  const auto shortened = tree.AttachChild(tall, 0, leaf);
  Check(tree.GetNodeLevel(shortened) == 2 && tree.GetNodeLevel(parent) == 1,
        "shared child height changed");
  // Removing the last tall branch must reduce root depth.
  tree.SetRootDirect(parent);
  const auto deeper = tree.AttachChild(parent, 0, tall);
  Check(tree.GetDepth() == 3 && tree.GetNodeLevel(deeper) == 3, "deeper attachment height");
  const auto shallow = tree.AttachChild(deeper, 0, leaf);
  Check(tree.GetDepth() == 1 && tree.GetNodeLevel(shallow) == 1, "root height did not shrink");
  children.fill(tall);
  (void)tree.BuildInternal(children);
  tree.SetRootDirect(shallow);
  Check(tree.GetDepth() == 1, "unpublished tall nodes changed published depth");
  tree.RecomputeDepth();
  Check(tree.GetDepth() == 1 && tree.GetNodeLevel(leaf) == 0, "recomputed heights disagree");
}

struct Header { uint32_t leaves = 0; };
template <uint32_t Dim> void SharedPath() {
  using Block = veng::LeafBlock<2, int, Dim>;
  using Node = veng::TopoNode<(1u << Dim), Header>;
  using Tree = veng::NaryTree<Block, Node>;
  using Spatial = veng::SpatialTree<Block, Node>;
  auto source = std::make_shared<Tree>();
  std::array<veng::NodeHandle, Tree::N> children;
  children.fill(veng::NodeHandle::Invalid());
  const auto lower = source->BuildInternal(children);
  children.fill(lower);
  const auto root = source->BuildInternal(children);
  source->topology()->SetRootDirect(root);
  veng::TreeReadView<Tree> frozen(*source);
  auto output = source->ForkAppendOnly();
  veng::GridDomain<Dim> domain; domain.extent = 3;
  Spatial spatial(output, domain);
  typename Spatial::Coord zero{};
  unsigned finalized = 0;
  auto finalize = [&](Node& node, const Tree& destination) {
    ++finalized; node.header.leaves = 0;
    for (uint32_t slot = 0; slot < Tree::N; ++slot) {
      const auto child = node.GetChild(slot);
      if (child.IsLeaf()) ++node.header.leaves;
      else if (child.IsInternal()) node.header.leaves += destination.LookupNode(child)->header.leaves;
    }
  };
  const auto inserted = spatial.EnsureLeafAt(zero, finalize);
  const auto found = spatial.FindVoxel(zero);
  Check(found && found->leafHandle == inserted.leafHandle, "new leaf is not reachable from root");
  Check(finalized == 2 && output->LookupNode(output->GetRoot())->header.leaves == 1,
        "changed ancestor metadata was not finalized");
  Check(source->GetRoot() == root && frozen.GetRoot() == root,
        "editing a fork changed an old root");
  Check(frozen.LookupNode(root)->GetChild(0) == lower &&
        frozen.LookupNode(lower)->GetChild(0) == veng::NodeHandle::Invalid(),
        "editing a spatial occurrence mutated shared nodes");
  for (uint32_t slot = 1; slot < Tree::N; ++slot)
    Check(output->LookupNode(output->GetRoot())->GetChild(slot) == lower,
          "untouched shared occurrence was rebuilt");
  const auto unchanged = output->GetRoot();
  (void)spatial.EnsureLeafAt(zero, finalize);
  Check(finalized == 2 && output->GetRoot() == unchanged, "existing path was rewritten");
  typename Spatial::Coord far{}; far.fill(7);
  bool failed = false;
  try { (void)spatial.EnsureLeafAt(far, [](Node&, const Tree&) { throw std::runtime_error("stop"); }); }
  catch (const std::runtime_error&) { failed = true; }
  Check(failed && output->GetRoot() == unchanged && !spatial.FindVoxel(far),
        "failed ancestor build published a partial path");
  (void)spatial.EnsureLeafAt(far, finalize);
  Check(spatial.FindVoxel(far).has_value() && spatial.FindVoxel(zero)->leafHandle == inserted.leafHandle,
        "retry lost another branch");
}

template <uint32_t Dim> void Populate() {
  using Block = veng::LeafBlock<2, int, Dim>;
  using Spatial = veng::SpatialTree<Block>;
  typename Spatial::Coord min{}, max{}; max.fill(8);
  Spatial tree(typename Spatial::Bounds(min, max));
  uint32_t count = 1; for (uint32_t d = 0; d < Dim; ++d) count *= 8;
  for (uint32_t i = 0; i < count; ++i) {
    typename Spatial::Coord coordinate{};
    auto remainder = i;
    for (uint32_t d = 0; d < Dim; ++d) { coordinate[d] = remainder % 8; remainder /= 8; }
    const auto leaf = tree.EnsureLeafAt(coordinate);
    const auto found = tree.FindVoxel(coordinate);
    Check(found && found->leafHandle == leaf.leafHandle && found->localCoord == leaf.localCoord,
          "coordinate insertion is not reachable at the requested location");
  }
  Check(tree.GetDepth() == 2, "populating a fixed domain changed its depth");
  const auto root = tree.GetTree()->GetRoot();
  tree.GetTree()->topology()->RecomputeDepth();
  Check(tree.GetDepth() == 2 && tree.GetTree()->GetRoot() == root, "structural height differs from grid depth");
}

template <uint32_t Dim> void Growth() {
  using Block = veng::LeafBlock<2, int, Dim>;
  using Spatial = veng::SpatialTree<Block>;
  Spatial tree;
  typename Spatial::Coord zero{};
  const auto initial = tree.EnsureLeafAt(zero);
  Check(tree.GetDepth() == 0 && tree.FindVoxel(zero)->leafHandle == initial.leafHandle,
        "empty leaf-sized domain gained an extra tree level");
  typename Spatial::Coord below{}, above{}; below.fill(-1); above.fill(7);
  (void)tree.EnsureLeafAt(below);
  (void)tree.EnsureLeafAt(above);
  Check(tree.FindVoxel(below).has_value() && tree.FindVoxel(above).has_value() &&
        tree.FindVoxel(zero)->leafHandle == initial.leafHandle, "domain growth lost old coverage");
  auto data = std::make_shared<veng::NaryTree<Block>>();
  veng::GridDomain<Dim> domain; domain.extent = 1;
  domain.min.fill(std::numeric_limits<int32_t>::min());
  Spatial full(data, domain);
  typename Spatial::Coord low = domain.min, high{}; high.fill(std::numeric_limits<int32_t>::max());
  const auto lowLeaf = full.EnsureLeafAt(low);
  (void)full.EnsureLeafAt(high);
  Check(full.GetDomainExtent() == 32 && full.FindVoxel(high).has_value() &&
        full.FindVoxel(low)->leafHandle == lowLeaf.leafHandle, "full signed grid lost a leaf");
  auto coarseData = std::make_shared<veng::NaryTree<Block>>();
  const auto coarse = coarseData->CreateLeaf();
  coarseData->topology()->SetRootDirect(coarse);
  veng::GridDomain<Dim> coarseDomain; coarseDomain.extent = 2;
  Spatial coarseTree(coarseData, coarseDomain);
  bool rejected = false;
  try { (void)coarseTree.EnsureLeafAt(zero); }
  catch (const std::invalid_argument&) { rejected = true; }
  Check(rejected && coarseData->GetRoot() == coarse, "coarse terminal was silently resampled");
  veng::GridDomain<Dim> limit; limit.extent = 1;
  limit.min.fill(std::numeric_limits<int32_t>::min() + 1);
  Spatial limited(std::make_shared<veng::NaryTree<Block>>(), limit);
  rejected = false;
  try { (void)limited.EnsureLeafAt(low); }
  catch (const std::out_of_range&) { rejected = true; }
  Check(rejected && limited.GetDomainMin() == limit.min, "overflowing growth changed the origin");
}
}

int main() {
  try {
    Heights();
    SharedPath<2>(); SharedPath<3>();
    Populate<2>(); Populate<3>();
    Growth<2>(); Growth<3>();
    std::cout << "tree invariants: heights, COW paths, snapshots, metadata, retries and grid growth passed\n";
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n'; return 1;
  }
}
