#include <voxengine/tree/ops/tree_reduce.h>
#include <voxengine/tree/data/nary_tree.h>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {
void Check(bool ok, const char* message) { if (!ok) throw std::runtime_error(message); }
using Block = veng::LeafBlock<2, double, 2>;
using Tree = veng::NaryTree<Block>;
veng::NodeHandle Leaf(Tree& tree, double value) { Block b; b.Fill(value); return tree.CreateLeaf(b); }
void OrderedArithmetic() {
  Tree tree(veng::EmptyTreeTopologyTag{});
  std::array<veng::NodeHandle, 4> children{Leaf(tree, 1e16), Leaf(tree, 1), Leaf(tree, -1e16), Leaf(tree, 2)};
  const auto root = tree.BuildInternal(children);
  auto reducer = veng::MakeOrderedTreeReducer<double>(tree,
      [](const Block& b) { return b.Data()[0]; }, [](double a, double b) { return a + b; });
  Check(reducer.Reduce(root) == 2, "floating addition reassociated");
  children.fill(Leaf(tree, -0.0));
  const auto zeroRoot = tree.BuildInternal(children);
  auto zeros = veng::MakeOrderedTreeReducer<double>(tree,
      [](const Block& b) { return b.Data()[0]; }, [](double a, double b) { return a + b; });
  Check(std::signbit(zeros.Reduce(zeroRoot)), "extra positive-zero identity introduced");
  bool range = false;
  try { reducer.Reduce(zeroRoot); } catch (const std::runtime_error&) { range = true; }
  Check(range, "captured arena capacity not enforced");
}
void SharingAndOrder() {
  Tree tree(veng::EmptyTreeTopologyTag{});
  const auto a = Leaf(tree, 1), b = Leaf(tree, 2);
  const auto child = tree.BuildInternal(std::array<veng::NodeHandle, 4>{a, b, a, b});
  std::array<veng::NodeHandle, 4> children; children.fill(child);
  const auto root = tree.BuildInternal(children);
  unsigned maps = 0;
  auto sum = veng::MakeOrderedTreeReducer<double>(tree,
      [&](const Block& block) { ++maps; return block.Data()[0]; }, [](double x, double y) { return x + y; });
  Check(sum.Reduce(root) == 24 && maps == 2, "DAG multiplicity or memoization incorrect");
  Check(sum.Reduce(child) == 6 && maps == 2, "cache not reusable across roots");
  auto text = veng::MakeOrderedTreeReducer<std::string>(tree,
      [](const Block& block) { return block.Data()[0] == 1 ? std::string("A") : std::string("B"); },
      [](const std::string& x, const std::string& y) { return "(" + x + y + ")"; });
  Check(text.Reduce(child) == "(((AB)A)B)", "left fold traversal order changed");
}
void ErrorsAndRetry() {
  Tree tree(veng::EmptyTreeTopologyTag{});
  const auto a = Leaf(tree, 3);
  std::array<veng::NodeHandle, 4> children; children.fill(a);
  const auto root = tree.BuildInternal(children);
  bool inject = true;
  auto reducer = veng::MakeOrderedTreeReducer<double>(tree,
      [&](const Block& block) { if (inject) throw std::runtime_error("injected"); return block.Data()[0]; },
      [](double x, double y) { return x + y; });
  bool failed = false;
  try { reducer.Reduce(root); } catch (const std::runtime_error&) { failed = true; }
  inject = false;
  Check(failed && reducer.Reduce(root) == 12, "failure poisoned reduction cache");
  for (auto handle : {veng::NodeHandle::Invalid(), veng::NodeHandle::Leaf(9999), veng::NodeHandle::Internal(9999)}) {
    bool rejected = false;
    try { reducer.Reduce(handle); } catch (const std::runtime_error&) { rejected = true; }
    Check(rejected, "invalid handle accepted");
  }
  auto node = *tree.LookupNode(root); node.SetChild(0, root); tree.SetInternalNode(root, node);
  auto cycle = veng::MakeOrderedTreeReducer<double>(tree,
      [](const Block& block) { return block.Data()[0]; }, [](double x, double y) { return x + y; });
  bool rejected = false;
  try { cycle.Reduce(root); } catch (const std::runtime_error&) { rejected = true; }
  Check(rejected, "cycle not rejected");
  // The caller defines the hole identity.
  auto holes = veng::MakeOrderedTreeReducer<double>(tree,
      [](const Block& block) { return block.Data()[0]; }, [](double x, double y) { return x + y; },
      [](veng::TreeReduceError, veng::NodeHandle) { return 0.0; });
  Check(holes.Reduce(veng::NodeHandle::Invalid()) == 0, "custom sparse policy ignored");
}
void MissingPayloads() {
  struct Slots { std::size_t Capacity() const { return 1; } };
  struct Topology { Slots slots; const Slots& NodeStorage() const { return slots; } };
  struct MissingTree {
    enum { N = 4 };
    Slots slots; Topology top;
    const Slots& leafStorage() const { return slots; }
    const Topology* topology() const { return &top; }
    const Block* GetLeafBlock(veng::NodeHandle) const { return nullptr; }
    const Tree::Node* LookupNode(veng::NodeHandle) const { return nullptr; }
  } tree;
  auto observed = veng::TreeReduceError::InvalidHandle;
  auto reducer = veng::MakeOrderedTreeReducer<double>(tree,
      [](const Block& b) { return b.Data()[0]; }, [](double a, double b) { return a + b; },
      [&](veng::TreeReduceError e, veng::NodeHandle) -> double { observed = e; throw std::runtime_error("missing"); });
  for (auto h : {veng::NodeHandle::Leaf(0), veng::NodeHandle::Internal(0)}) {
    bool failed = false;
    try { reducer.Reduce(h); } catch (const std::runtime_error&) { failed = true; }
    Check(failed && observed == (h.IsLeaf() ? veng::TreeReduceError::MissingLeaf : veng::TreeReduceError::MissingInternal),
          "missing payload error was misclassified");
  }
}
}
int main() {
  try { OrderedArithmetic(); SharingAndOrder(); ErrorsAndRetry(); MissingPayloads();
    std::cout << "ordered reduction, DAG multiplicity, IEEE zero, errors and retry passed\n";
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
