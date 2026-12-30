#include <voxengine/tree/ops/tree_patch.h>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {
using Block = veng::LeafBlock<2, uint32_t, 2>;
using Tree = veng::NaryTree<Block>;
using Paths = veng::SparseTreePaths<Tree::N>;
void Check(bool condition, const char* message) { if (!condition) throw std::runtime_error(message); }
Tree Uniform(uint32_t depth) {
  Tree tree(veng::EmptyTreeTopologyTag{});
  Block block; block.Fill(4);
  auto root = tree.CreateLeaf(block);
  for (uint32_t level = 0; level < depth; ++level) {
    std::array<veng::NodeHandle, Tree::N> children; children.fill(root);
    root = tree.BuildInternal(children);
  }
  tree.topology()->SetRoot(root);
  return tree;
}
veng::NodeHandle At(const Tree& tree, std::initializer_list<uint32_t> path) {
  auto handle = tree.GetRoot();
  for (const auto child : path) handle = tree.LookupNode(handle)->GetChild(child);
  return handle;
}
void SharedOccurrences() {
  auto source = Uniform(2);
  Paths paths;
  const auto* first = &paths.MarkPath({0, 0});
  const auto* second = &paths.MarkPath({1, 0});
  unsigned leaves = 0, ancestors = 0;
  const auto output = veng::PatchTree(source, paths,
      [&](const Block& old, const Paths& selected) {
        ++leaves;
        Check(&selected == first || &selected == second, "selection identity lost");
        auto next = old; next.Fill(&selected == first ? 11 : 22); return next;
      }, [&](Tree::Node&, const Tree&) { ++ancestors; });
  Check(leaves == 2 && ancestors == 3, "patch visited shared occurrence incorrectly");
  Check(output->GetLeafBlock(At(*output, {0, 0}))->Get(0, 0) == 11, "first occurrence unchanged");
  Check(output->GetLeafBlock(At(*output, {1, 0}))->Get(0, 0) == 22, "second occurrence conflated with first");
  Check(At(*output, {2}) == At(source, {2}) && At(*output, {0, 1}) == At(source, {0, 1}), "unmarked subtree not shared");
  Check(source.GetLeafBlock(At(source, {0, 0}))->Get(0, 0) == 4, "source overwritten");
}
void EmptyAndInvalidPaths() {
  auto leaf = Uniform(0);
  Paths empty;
  auto unchanged = veng::PatchTree(leaf, empty, [](const Block&, const Paths&) -> Block { throw std::runtime_error("empty selection executed"); });
  Check(unchanged->GetRoot() == leaf.GetRoot(), "empty selection changed root");
  empty.MarkPath({});
  const auto changed = veng::PatchTree(leaf, empty, [](Block block, const Paths&) { block.Fill(9); return block; });
  Check(changed->GetLeafBlock(changed->GetRoot())->Get(0, 0) == 9, "root-leaf patch failed");
  auto internal = Uniform(1);
  for (unsigned mode = 0; mode < 4; ++mode) {
    Paths paths;
    if (mode == 0) paths.MarkPath({});
    if (mode == 1) paths.MarkPath({0, 0});
    if (mode == 2) { paths.MarkPath({0}); paths.MarkPath({0, 0}); }
    if (mode == 3) {
      auto root = *internal.LookupNode(internal.GetRoot());
      root.SetChild(0, veng::NodeHandle::Invalid());
      internal.topology()->SetRoot(internal.BuildInternal(root));
      paths.MarkPath({0});
    }
    bool rejected = false;
    try { (void)veng::PatchTree(internal, paths, [](Block block, const Paths&) { return block; }); }
    catch (const std::invalid_argument&) { rejected = true; }
    Check(rejected, "invalid patch path accepted");
  }
  Paths invalid;
  const std::array<int, 2> bad{0, -1};
  bool rejected = false;
  try { invalid.MarkPath(bad.begin(), bad.end()); } catch (const std::out_of_range&) { rejected = true; }
  Check(rejected && !invalid.HasPaths(), "invalid mark partially mutated selection");
}
void SparseDeepDag() {
  auto tree = Uniform(30);
  const auto original = tree.GetRoot();
  Paths paths;
  const std::vector<uint32_t> path(30, 0);
  paths.MarkPath(path.begin(), path.end());
  unsigned leaves = 0, ancestors = 0;
  const auto result = veng::PatchTree(tree, paths, [&](Block block, const Paths&) {
    ++leaves; block.Fill(8); return block;
  }, [&](Tree::Node&, const Tree&) { ++ancestors; });
  Check(leaves == 1 && ancestors == 30, "patch expanded a deep shared DAG");
  Check(tree.GetRoot() == original && result->GetRoot() != original, "patch changed wrong root");
  bool rejected = false;
  try { (void)veng::PatchTree(tree, paths, [](const Block&, const Paths&) -> Block { throw std::runtime_error("injected failure"); }); }
  catch (const std::runtime_error&) { rejected = true; }
  Check(rejected && tree.GetRoot() == original, "throwing patch changed source root");
}
}
int main() {
  try {
    SharedOccurrences(); EmptyAndInvalidPaths(); SparseDeepDag();
    std::cout << "occurrence-aware sparse patch checks passed\n";
  } catch (const std::exception& error) { std::cerr << error.what() << '\n'; return 1; }
}
