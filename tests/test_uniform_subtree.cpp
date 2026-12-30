#include <voxengine/tree/ops/uniform_subtree.h>
#include <voxengine/tree/data/nary_tree.h>
#include <iostream>
#include <stdexcept>

namespace {
void Check(bool ok) { if (!ok) throw std::runtime_error("uniform subtree contract mismatch"); }
template <uint32_t D>
void SharedChains() {
  using Block = veng::LeafBlock<2, int, D>;
  using Tree = veng::NaryTree<Block>;
  Tree tree(veng::EmptyTreeTopologyTag{});
  const auto root = tree.GetRoot();
  unsigned leaves = 0, nodes = 0;
  auto builder = veng::MakeUniformSubtreeBuilder<int>(tree,
      [&](int value) { ++leaves; Block b; b.Fill(value); return b; },
      [&](auto&, const auto&) { ++nodes; });
  const auto deep = builder.Get(30, 7);
  Check(leaves == 1 && nodes == 30 && builder.CachedSubtreeCount() == 31);
  Check(tree.GetRoot() == root && builder.Get(30, 7) == deep);
  auto h = deep;
  for (unsigned height = 30; height > 0; --height) {
    Check(h == builder.Get(height, 7));
    const auto* n = tree.LookupNode(h);
    for (unsigned c = 1; c < Tree::N; ++c) Check(n->GetChild(c) == n->GetChild(0));
    h = n->GetChild(0);
  }
  Check(h == builder.Get(0, 7));
  for (auto value : tree.GetLeafBlock(h)->Data()) Check(value == 7);
  Check(builder.Get(3, 9) != builder.Get(3, 7));
  Check(leaves == 2 && nodes == 33);
  Tree independent(veng::EmptyTreeTopologyTag{});
  auto second = veng::MakeUniformSubtreeBuilder<int>(independent,
      [](int value) { Block b; b.Fill(value); return b; });
  second.Get(2, 15);
  Check(tree.GetLeafBlock(h)->Data()[0] == 7);
}
void MetadataAndRetry() {
  struct Header { int sum = 0; };
  using Block = veng::LeafBlock<2, int, 2, Header>;
  using Tree = veng::NaryTree<Block, veng::TopoNode<4, Header>>;
  Tree tree(veng::EmptyTreeTopologyTag{});
  bool fail = true;
  auto builder = veng::MakeUniformSubtreeBuilder<int>(tree,
      [](int value) { Block b; b.Fill(value); b.header.sum = 4 * value; return b; },
      [&](Tree::Node& node, const Tree& arena) {
        const auto c = node.GetChild(0);
        const int childSum = c.IsLeaf() ? arena.GetLeafBlock(c)->header.sum
                                       : arena.LookupNode(c)->header.sum;
        if (childSum == 32 && fail) throw std::runtime_error("injected failure");
        node.header.sum = 4 * childSum;
      });
  const auto root = tree.GetRoot();
  try { builder.Get(3, 2); Check(false); } catch (const std::runtime_error&) {}
  Check(builder.CachedSubtreeCount() == 2 && tree.GetRoot() == root);
  fail = false;
  const auto h = builder.Get(3, 2);
  Check(tree.LookupNode(h)->header.sum == 512);
  Check(builder.CachedSubtreeCount() == 4 && tree.GetRoot() == root);
}
}
int main() {
  try {
    SharedChains<2>(); SharedChains<3>(); MetadataAndRetry();
    std::cout << "2D/3D uniform chains, sharing, metadata and exception retry passed\n";
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
