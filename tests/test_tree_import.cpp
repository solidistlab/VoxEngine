#include <voxengine/tree/ops/tree_import.h>
#include <voxengine/tree/data/nary_tree.h>
#include <iostream>
#include <stdexcept>

namespace {
using Block = veng::LeafBlock<2, uint32_t, 2>;
using Tree = veng::NaryTree<Block>;
void Check(bool condition, const char* message) { if (!condition) throw std::runtime_error(message); }
veng::NodeHandle Leaf(Tree& tree, uint32_t value) { Block block; block.Fill(value); return tree.CreateLeaf(block); }
void IndependentArenasAndMultipleRoots() {
  Tree a(veng::EmptyTreeTopologyTag{}), b(veng::EmptyTreeTopologyTag{}), target(veng::EmptyTreeTopologyTag{});
  const auto aLeaf = Leaf(a, 11), bLeaf = Leaf(b, 22), occupied = Leaf(target, 99);
  Check(aLeaf == bLeaf && aLeaf == occupied, "coincident handles not exercised");
  target.topology()->SetRoot(occupied);
  const auto aRoot = a.BuildInternal(std::array<veng::NodeHandle, 4>{aLeaf, aLeaf, aLeaf, veng::NodeHandle::Invalid()});
  const auto second = Leaf(a, 33);
  const auto secondRoot = a.BuildInternal(std::array<veng::NodeHandle, 4>{aLeaf, second, aLeaf, second});
  unsigned copies = 0;
  auto importer = veng::MakeTreeImporter(a, target, [&](const Block& block) { ++copies; return block; });
  const auto imported = importer.Import(aRoot);
  const auto importedSecond = importer.Import(secondRoot);
  Check(importer.Import(aRoot) == imported && copies == 2, "shared source leaf copied repeatedly");
  const auto* node = target.LookupNode(imported);
  Check(node && node->GetChild(0) == node->GetChild(1), "DAG sharing lost");
  Check(!node->GetChild(3).IsValid(), "sparse hole lost");
  Check(target.LookupNode(importedSecond)->GetChild(0) == node->GetChild(0), "multi-root sharing lost");
  auto otherImporter = veng::MakeTreeImporter(b, target);
  const auto other = otherImporter.Import(bLeaf);
  Check(target.GetLeafBlock(other)->Get(0, 0) == 22, "another source's handle reused as content");
  Check(target.GetLeafBlock(node->GetChild(0))->Get(0, 0) == 11, "occupied destination handle reused");
  Check(target.GetRoot() == occupied, "import published a destination root");
}
void MissingAndRetry() {
  Tree source(veng::EmptyTreeTopologyTag{}), target(veng::EmptyTreeTopologyTag{});
  const auto leaf = Leaf(source, 7);
  bool fail = true;
  auto importer = veng::MakeTreeImporter(source, target, [&](const Block& value) {
    if (fail) { fail = false; throw std::runtime_error("injected failure"); }
    return value;
  });
  bool rejected = false;
  try { (void)importer.Import(leaf); } catch (const std::runtime_error&) { rejected = true; }
  Check(rejected && importer.CachedNodeCount() == 0, "failed visit poisoned import cache");
  Check(target.GetLeafBlock(importer.Import(leaf))->Get(0, 0) == 7, "retry after exception failed");
  auto strict = veng::MakeTreeImporter(source, target);
  rejected = false;
  try { (void)strict.Import(veng::NodeHandle::Leaf(999)); } catch (const std::invalid_argument&) { rejected = true; }
  Check(rejected, "missing valid handle accepted");
  auto skipMissing = veng::MakeTreeImporter(source, target, veng::CopyImportedLeaf{},
      veng::CopyImportedNode{}, veng::ReturnInvalidTreePayload{});
  Check(!skipMissing.Import(veng::NodeHandle::Leaf(999)).IsValid(), "explicit missing policy ignored");
  Check(!strict.Import(veng::NodeHandle::Invalid()).IsValid(), "invalid hole rejected");
}
void MetadataAndLifetime() {
  struct Metadata { uint32_t checksum = 0; };
  using B = veng::LeafBlock<2, uint32_t, 2, Metadata>;
  using T = veng::NaryTree<B, veng::TopoNode<4, Metadata>>;
  T target(veng::EmptyTreeTopologyTag{});
  veng::NodeHandle imported;
  {
    T source(veng::EmptyTreeTopologyTag{});
    B block; block.Fill(5); block.header.checksum = 20;
    const auto leaf = source.CreateLeaf(block);
    std::array<veng::NodeHandle, 4> children; children.fill(leaf);
    T::Node root(children); root.header.checksum = 80;
    auto importer = veng::MakeTreeImporter(source, target);
    imported = importer.Import(source.BuildInternal(root));
  }
  const auto* root = target.LookupNode(imported);
  Check(root && root->header.checksum == 80, "node metadata or lifetime lost");
  Check(target.GetLeafBlock(root->GetChild(0))->header.checksum == 20, "leaf metadata lost");
}
struct CycleGraph {
  static constexpr uint32_t N = 2;
  using Node = veng::TopoNode<2>;
  Node node{std::array<veng::NodeHandle, 2>{veng::NodeHandle::Internal(0), veng::NodeHandle::Invalid()}};
  const Block* GetLeafBlock(veng::NodeHandle) const { return nullptr; }
  const Node* LookupNode(veng::NodeHandle) const { return &node; }
  veng::NodeHandle CreateLeaf(const Block&) { return veng::NodeHandle::Leaf(0); }
  veng::NodeHandle BuildInternal(const Node&) { return veng::NodeHandle::Internal(0); }
};
void Cycles() {
  CycleGraph source, target;
  auto importer = veng::MakeTreeImporter(source, target);
  bool rejected = false;
  try { (void)importer.Import(veng::NodeHandle::Internal(0)); }
  catch (const std::invalid_argument&) { rejected = true; }
  Check(rejected && importer.CachedNodeCount() == 0, "cycle was not safely rejected");
}
}
int main() {
  try {
    IndependentArenasAndMultipleRoots(); MissingAndRetry(); MetadataAndLifetime(); Cycles();
    std::cout << "cross-arena import checks passed\n";
  } catch (const std::exception& error) { std::cerr << error.what() << '\n'; return 1; }
}
