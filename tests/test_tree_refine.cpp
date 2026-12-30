#include <voxengine/tree/ops/tree_refine.h>
#include <voxengine/tree/ops/tree_neighborhood_transform.h>
#include <voxengine/tree/data/nary_tree.h>
#include <iostream>
#include <stdexcept>

namespace {
void Check(bool ok, const char* message) { if (!ok) throw std::runtime_error(message); }
template <uint32_t Dim, uint32_t Side>
void ChildBlocksAndMetadata() {
  struct Header { uint64_t sum = 0; };
  using Block = veng::LeafBlock<Side, uint32_t, Dim, Header>;
  using Tree = veng::NaryTree<Block, veng::TopoNode<(1u << Dim), Header>>;
  Tree tree(veng::EmptyTreeTopologyTag{});
  std::array<Block, Tree::N> blocks{};
  uint64_t expected = 0;
  for (uint32_t child = 0; child < Tree::N; ++child) {
    for (uint32_t i = 0; i < Block::TOTAL_CELLS; ++i) {
      blocks[child][i] = (child % 2) * 100 + i;
      blocks[child].header.sum += blocks[child][i];
    }
    expected += blocks[child].header.sum;
  }
  unsigned builds = 0;
  const auto initialRoot = tree.GetRoot();
  const auto make = [&] {
    return veng::BuildRefinedLeaf(tree, blocks,
        [](auto& node, const auto& arena) {
          node.header.sum = 0;
          for (uint32_t c = 0; c < Tree::N; ++c)
            node.header.sum += arena.GetLeafBlock(node.GetChild(c))->header.sum;
        }, [&](auto event) { Check(event == veng::MultiTreeEvent::Internal, "unexpected refined-leaf event"); ++builds; });
  };
  const auto root = make();
  const auto* node = tree.LookupNode(root);
  Check(node && node->header.sum == expected, "refined parent metadata missing");
  for (uint32_t c = 0; c < Tree::N; ++c) {
    Check(tree.GetLeafBlock(node->GetChild(c))->Data() == blocks[c].Data(), "refined child order or values changed");
    Check(node->GetChild(c) == node->GetChild(c % 2), "equal refined children were not shared");
  }
  const auto leaves = tree.leafStorage().Capacity();
  const auto nodes = tree.topology()->NodeStorage().Capacity();
  Check(make() == root && tree.leafStorage().Capacity() == leaves &&
        tree.topology()->NodeStorage().Capacity() == nodes && builds == 2, "repeat refinement lost interning");
  Check(tree.GetRoot() == initialRoot, "refinement published a root");
  bool failed = false;
  volatile bool metadataFailure = true;
  try {
    veng::BuildRefinedLeaf(tree, blocks, [&](auto&, const auto&) {
      if (metadataFailure) throw std::runtime_error("metadata failure");
    });
  } catch (const std::runtime_error&) { failed = true; }
  Check(failed && tree.GetRoot() == initialRoot, "metadata failure altered the published root");
}
void SharedOperationAndRetry() {
  using Block = veng::LeafBlock<2, int, 2>;
  using Tree = veng::NaryTree<Block>;
  Tree output(veng::EmptyTreeTopologyTag{});
  unsigned first = 0, second = 0, fourth = 0;
  bool inject = true;
  auto operation = veng::MakeNeighborhoodTransformOperation<int>(output,
      [](int state, uint32_t depth) { return std::array<int, 2>{state, static_cast<int>(depth)}; },
      [](const auto& key) { return std::hash<int>{}(key[0] * 31 + key[1]); },
      [](int, uint32_t) { return false; }, [](int, uint32_t depth) { return depth == 0; },
      [&](int state, uint32_t, Tree& destination) {
        if (state == 1) ++first;
        if (state == 2) { ++second; if (inject) throw std::runtime_error("transient failure"); }
        if (state == 4) ++fourth;
        std::array<Block, Tree::N> blocks;
        for (auto& b : blocks) b.Fill(state * 10);
        return veng::BuildRefinedLeaf(destination, blocks);
      }, [](int state, uint32_t child, uint32_t) { return child % 2 ? (state == 3 ? 4 : 2) : 1; });
  const auto published = output.GetRoot();
  bool failed = false;
  try { operation.Transform(0, 1); } catch (const std::runtime_error&) { failed = true; }
  Check(failed && operation.CachedStateCount() == 1 && first == 1 && second == 1,
        "failure did not retain completed descendant / clear pending entries");
  inject = false;
  const auto root = operation.Transform(0, 1);
  Check(first == 1 && second == 2 && operation.CachedStateCount() == 3, "retry recomputed a completed descendant");
  const auto repeated = operation.Transform(0, 1);
  const auto shared = operation.Transform(1, 0);
  Check(repeated == root && output.LookupNode(root)->GetChild(0) == shared && first == 1,
        "cache not shared across transform entries");
  const auto another = operation.Transform(3, 1);
  Check(output.LookupNode(another)->GetChild(0) == shared && first == 1 && fourth == 1 &&
        operation.CachedStateCount() == 5, "partially overlapping entries lost reuse");
  // Level is part of the cache key.
  const auto shallow = operation.Transform(0, 0);
  Check(shallow != root && operation.CachedStateCount() == 6, "level-aware key conflated states");
  Check(output.GetRoot() == published, "operation published a root");

  Tree independent(veng::EmptyTreeTopologyTag{});
  auto other = veng::MakeNeighborhoodTransformOperation<int>(independent,
      [](int state, uint32_t) { return state; }, std::hash<int>{},
      [](int, uint32_t) { return false; }, [](int, uint32_t) { return true; },
      [](int, uint32_t, Tree& tree) { Block b; b.Fill(99); return tree.CreateLeaf(b); },
      [](int state, uint32_t, uint32_t) { return state; });
  Check(independent.GetLeafBlock(other.Transform(1, 0))->Data()[0] == 99 &&
        first == 1, "cache leaked across independently bound operations");
}
}
int main() {
  try {
    ChildBlocksAndMetadata<2, 2>(); ChildBlocksAndMetadata<2, 4>(); ChildBlocksAndMetadata<3, 2>();
    SharedOperationAndRetry();
    std::cout << "2D/3D refined children, metadata, cross-entry cache and exception retry passed\n";
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
