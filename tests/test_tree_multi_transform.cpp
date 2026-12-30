#include <voxengine/tree/ops/tree_multi_transform.h>
#include <voxengine/tree/data/nary_tree.h>
#include <iostream>
#include <stdexcept>

namespace {
void Check(bool ok, const char* message) { if (!ok) throw std::runtime_error(message); }
template <typename T> using Tree = veng::NaryTree<veng::LeafBlock<2, T, 2>>;
template <typename T> veng::NodeHandle Leaf(Tree<T>& tree, T base) {
  typename Tree<T>::Block b;
  for (uint32_t i = 0; i < 4; ++i) b[i] = static_cast<T>(base + static_cast<T>(i));
  return tree.CreateLeaf(b);
}
void HeterogeneousBroadcast() {
  Tree<int> left(veng::EmptyTreeTopologyTag{});
  Tree<double> right(veng::EmptyTreeTopologyTag{});
  Tree<unsigned> third(veng::EmptyTreeTopologyTag{});
  Tree<long> output(veng::EmptyTreeTopologyTag{});
  const auto l = Leaf(left, 10), t = Leaf(third, 30u);
  const auto r0 = Leaf(right, 20.0), r1 = Leaf(right, 40.0);
  const auto r = right.BuildInternal(std::array<veng::NodeHandle, 4>{r0, r1, r0, r1});
  const auto original = output.GetRoot();
  const auto& a = left; const auto& b = right; const auto& c = third;
  unsigned calls = 0, hits = 0;
  auto transform = [&](const auto* lb, const auto* rb, const auto* tb) {
    ++calls; Tree<long>::Block result;
    for (uint32_t i = 0; i < 4; ++i)
      result[i] = static_cast<long>((*lb)[i] + (*rb)[i] + (*tb)[i]);
    return result;
  };
  const auto root = veng::TransformTreeInputs(output, std::tie(a, b, c),
      std::array<veng::NodeHandle, 3>{l, r, t}, transform, veng::DefaultMultiTreeMetadata{},
      veng::RejectMissingMultiTreeNode{}, [&](auto e) { if (e == veng::MultiTreeEvent::CacheHit) ++hits; });
  Check(calls == 2 && hits == 2, "shared tuples were not memoized");
  const auto* node = output.LookupNode(root);
  for (uint32_t child = 0; child < 4; ++child) {
    const auto* block = output.GetLeafBlock(node->GetChild(child));
    for (uint32_t i = 0; i < 4; ++i)
      Check((*block)[i] == (child % 2 == 0 ? 60 : 80) + 3 * static_cast<long>(i), "broadcast changed leaf pattern");
  }
  Check(node->GetChild(0) == node->GetChild(2) && output.GetRoot() == original, "sharing or root publication changed");
}
void SparseAndFailures() {
  Tree<int> first(veng::EmptyTreeTopologyTag{}), second(veng::EmptyTreeTopologyTag{}), output(veng::EmptyTreeTopologyTag{});
  const auto a = Leaf(first, 7), b = Leaf(second, 19);
  Check(a == b, "test needs coincident handles in independent arenas");
  const auto& x = first; const auto& y = second;
  const auto apply = [&](veng::NodeHandle ah, veng::NodeHandle bh) {
    return veng::TransformTreeInputs(output, std::tie(x, y), std::array<veng::NodeHandle, 2>{ah, bh},
        [](const auto* l, const auto* r) { Tree<int>::Block block; block.Fill((l ? (*l)[0] : 100) + (r ? (*r)[0] : 200)); return block; });
  };
  const auto invalid = veng::NodeHandle::Invalid();
  Check(output.GetLeafBlock(apply(a, b))->Data()[0] == 26, "independent arena identities conflated");
  Check(output.GetLeafBlock(apply(invalid, b))->Data()[0] == 119, "sparse leaf policy lost");
  Check(!apply(invalid, invalid).IsValid(), "all-hole tuple materialized a leaf");
  Check(output.GetLeafBlock(apply(veng::NodeHandle::Leaf(1000), b))->Data()[0] == 119, "missing leaf pointer policy changed");
  bool missing = false;
  try { apply(veng::NodeHandle::Internal(1000), b); } catch (const std::runtime_error&) { missing = true; }
  Check(missing, "missing internal payload was broadcast");
  const auto oldRoot = output.GetRoot();
  bool failed = false;
  try {
    veng::TransformTreeInputs(output, std::tie(x, y), std::array<veng::NodeHandle, 2>{a, b},
        [](const auto*, const auto*) -> Tree<int>::Block { throw std::runtime_error("injected"); });
  } catch (const std::runtime_error&) { failed = true; }
  Check(failed && output.GetRoot() == oldRoot && first.GetLeafBlock(a)->Data()[0] == 7, "failure published a root or overwrote input");
  Tree<int>::Node cycle;
  const auto h = first.BuildInternal(cycle); cycle.SetChild(0, h); first.SetInternalNode(h, cycle);
  bool cyclic = false;
  try { apply(h, b); } catch (const std::invalid_argument&) { cyclic = true; }
  Check(cyclic, "cyclic input not rejected");
}
void MetadataAndAppendOnly() {
  struct Header { int total = 0; };
  using Block = veng::LeafBlock<2, int, 3, Header>;
  using Arena = veng::NaryTree<Block, veng::TopoNode<8, Header>>;
  Arena a(veng::EmptyTreeTopologyTag{}), b(veng::EmptyTreeTopologyTag{});
  Block block; block.Fill(3); block.header.total = 24;
  const auto l = a.CreateLeaf(block), r = b.CreateLeaf(block);
  std::array<veng::NodeHandle, 8> children; children.fill(l);
  a.topology()->SetRoot(a.BuildInternal(children));
  auto output = a.ForkAppendOnly();
  const auto oldRoot = a.GetRoot(); const auto& ca = a; const auto& cb = b;
  const auto root = veng::TransformTreeInputs(*output, std::tie(ca, cb),
      std::array<veng::NodeHandle, 2>{oldRoot, r}, [](const Block* x, const Block* y) {
        Block result; result.Fill(x->Data()[0] + y->Data()[0]); result.header.total = 48; return result;
      }, [](auto& node, const auto& arena) {
        node.header.total = 0;
        for (uint32_t c = 0; c < 8; ++c) node.header.total += arena.GetLeafBlock(node.GetChild(c))->header.total;
      });
  Check(output->LookupNode(root)->header.total == 384, "derived node metadata missing");
  Check(a.GetRoot() == oldRoot && output->GetRoot() == oldRoot && a.GetLeafBlock(l)->Data()[0] == 3,
        "append-only transform altered roots or source data");
}
}
int main() {
  try { HeterogeneousBroadcast(); SparseAndFailures(); MetadataAndAppendOnly();
    std::cout << "heterogeneous multi-input transforms, broadcasting, sparse inputs and ownership passed\n";
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
