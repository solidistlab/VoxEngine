#include "voxengine/tree/ops/dag_algorithms.h"
#include "voxengine/tree/ops/tree_reduce.h"
#include "voxengine/tree/data/nary_tree.h"
#include <iostream>
#include <string>
#include <vector>

namespace {
void Check(bool ok, const char* message) { if (!ok) throw std::runtime_error(message); }
template<class F> void Throws(F call, const char* message) {
  bool failed = false;
  try { call(); } catch (const std::runtime_error& e) { failed = message == std::string(e.what()); }
  Check(failed, "exception type, text or retry changed");
}
void Imports() {
  struct Node { bool leaf; int value; std::array<int, 2> children; };
  const std::vector<Node> nodes{{true, 7, {}}, {false, 0, {0, 0}},
                              {false, 0, {1, 1}}, {false, 0, {0, 3}}};
  unsigned charged = 0;
  bool inject = false;
  auto make = [&](size_t capacity) {
    return veng::MakeMappedDagImporter<int, std::string, 2>(
        [&](int h) { return nodes.at(h).leaf; },
        [&](int h) { return nodes.at(h).children; },
        [&](int h) { if (inject) throw std::runtime_error("leaf"); return std::to_string(nodes.at(h).value); },
        [](int, const auto& c) { return "(" + c[0] + c[1] + ")"; },
        [](int h) -> std::optional<std::string> { if (h < 0) return "persistent"; return std::nullopt; },
        [&](int h) { if (h >= int(nodes.size())) throw std::runtime_error("range"); ++charged; },
        [](int) { return std::runtime_error("cycle"); }, capacity);
  };
  auto all = make(100);
  Check(all.Import(2) == "((77)(77))" && charged == 3 && all.CachedNodeCount() == 3,
        "distinct source/result handles or sharing lost");
  Check(all.Import(-1) == "persistent" && charged == 3 && all.CachedNodeCount() == 3,
        "persistent shortcut charged or cached");
  Throws([&] { all.Import(3); }, "cycle");
  Throws([&] { all.Import(3); }, "cycle");
  Throws([&] { all.Import(99); }, "range");
  Check(all.Import(2) == "((77)(77))", "failure poisoned completed descendants");
  for (size_t capacity : {size_t{0}, size_t{1}, size_t{2}}) {
    charged = 0;
    auto bounded = make(capacity);
    Check(bounded.Import(2) == "((77)(77))" && bounded.CachedNodeCount() <= capacity,
          "bounded memo contract changed");
    // A cache clear in child 0 must preserve the cycle guard.
    Throws([&] { bounded.Import(3); }, "cycle");
  }
  inject = true;
  auto retry = make(100);
  Throws([&] { retry.Import(2); }, "leaf");
  inject = false;
  Check(retry.Import(2) == "((77)(77))", "failed import cannot retry");
  unsigned budget = 2;
  auto limited = veng::MakeMappedDagImporter<int, int, 2>(
      [&](int h) { return nodes.at(h).leaf; }, [&](int h) { return nodes.at(h).children; },
      [](int) { return 7; }, [](int, const auto& c) { return c[0] + c[1]; },
      veng::NoDagImportShortcut<int>{}, [&](int) { if (!budget) throw std::runtime_error("budget"); --budget; });
  Throws([&] { limited.Import(2); }, "budget");
  budget = 3;
  Check(limited.Import(2) == 28 && budget == 0, "budget callback ordering or retry changed");
}

using Block = veng::LeafBlock<2, int, 2>;
using Tree = veng::NaryTree<Block>;
void ResolvedHandles() {
  // Both tables need the captured hash. Resolved shortcuts bypass both.
  const auto hash = [salt = 431u](int source) noexcept { return size_t(unsigned(source) ^ salt); };
  unsigned begins = 0;
  auto importer = veng::MakeMappedDagImporter<int, veng::NodeHandle, 2>(
      [](int) { return true; }, [](int) { return std::array<int, 2>{0, 0}; },
      [](int h) { return veng::NodeHandle::Leaf(unsigned(h)); },
      [](int, const auto&) { return veng::NodeHandle::Internal(0); },
      [](int h) -> std::optional<veng::NodeHandle> {
        if (h == -1) return veng::NodeHandle::Invalid();
        if (h == -2) return veng::NodeHandle::Leaf(7);
        return std::nullopt;
      }, [&](int) { ++begins; }, veng::RejectMappedDagCycle{}, 100, hash);
  Check(!importer.Import(-1).IsValid() && importer.Import(-2) == veng::NodeHandle::Leaf(7),
        "resolved invalid/persistent handles were treated as misses");
  Check(begins == 0 && importer.CachedNodeCount() == 0, "shortcut consumed budget/cache");
  Check(importer.Import(3) == veng::NodeHandle::Leaf(3) && importer.Import(3) == veng::NodeHandle::Leaf(3)
        && begins == 1 && importer.CachedNodeCount() == 1, "stateful hash memo binding changed");
}
void Summaries() {
  Tree tree(veng::EmptyTreeTopologyTag{});
  Block b; b.Fill(1); auto one = tree.CreateLeaf(b);
  b.Fill(0); auto zero = tree.CreateLeaf(b);
  const auto sub = tree.BuildInternal(std::array<veng::NodeHandle, 4>{one, zero, one, zero});
  const auto root = tree.BuildInternal(std::array<veng::NodeHandle, 4>{sub, sub, sub, sub});
  std::vector<uint32_t> visited;
  unsigned maps = 0;
  auto full = veng::MakeSparseTreeReducer<int>(tree,
      [&](const Block& block) { ++maps; return block[0]; }, [](int a, int c) { return a + c; },
      veng::RejectTreeReduceError<int>{}, veng::NeverStopTreeReduction{},
      [&](veng::NodeHandle h, int) { visited.push_back(h.GetRaw()); });
  Check(full.Reduce(root) == 8 && maps == 2 && full.CachedNodeCount() == 4,
        "sparse fold lost multiplicity or full visitation");
  Check(visited == std::vector<uint32_t>{one.GetRaw(), zero.GetRaw(), sub.GetRaw(), root.GetRaw()},
        "after callback order changed");
  auto flags = full.TakeValues();
  Check(flags.size() == 4 && flags.at(root.GetRaw()) == 8, "complete memo extraction lost flags");
  maps = 0;
  auto early = veng::MakeSparseTreeReducer<bool>(tree,
      [&](const Block& block) { ++maps; return block[0] == 1; }, [](bool a, bool c) { return a || c; },
      veng::RejectTreeReduceError<bool>{}, [](bool result) { return result; });
  Check(early.Reduce(root) && maps == 1 && early.CachedNodeCount() == 3,
        "early exit evaluated later children");
  bool fail = true;
  auto retry = veng::MakeSparseTreeReducer<int>(tree,
      [&](const Block& block) { if (fail && block[0] == 0) throw std::runtime_error("retry"); return block[0]; },
      [](int a, int c) { return a + c; });
  Throws([&] { retry.Reduce(root); }, "retry");
  Check(retry.CachedNodeCount() == 1, "completed descendant lost after failure");
  fail = false;
  Check(retry.Reduce(root) == 8, "summary retry poisoned active path");
  auto forgiving = veng::MakeSparseTreeReducer<bool>(tree,
      [](const Block&) { return true; }, [](bool a, bool c) { return a || c; },
      [](veng::TreeReduceError, veng::NodeHandle) { return false; });
  for (auto h : {veng::NodeHandle{}, veng::NodeHandle::Leaf(99999), veng::NodeHandle::Internal(99999)})
    Check(!forgiving.Reduce(h) && forgiving.CachedNodeCount() == 0, "invalid handle cached");
  auto node = *tree.LookupNode(root); node.SetChild(0, root); tree.SetInternalNode(root, node);
  auto cycle = veng::MakeSparseTreeReducer<int>(tree, [](const Block& block) { return block[0]; },
      [](int a, int c) { return a + c; },
      [](veng::TreeReduceError error, veng::NodeHandle) -> int {
        if (error == veng::TreeReduceError::Cycle) throw std::runtime_error("cycle");
        return 0;
      });
  Throws([&] { cycle.Reduce(root); }, "cycle");
  Throws([&] { cycle.Reduce(root); }, "cycle");
}
// Sparse capacity must stay cheap. Cache valid holes and ignore invalid handles.
void SparseHoles() {
  struct Slots { size_t Capacity() const { return size_t{1} << 30; } };
  struct Topology { Slots slots; const Slots& NodeStorage() const { return slots; } };
  struct Missing {
    enum { N = 4 }; Slots slots; Topology top;
    const Slots& leafStorage() const { return slots; }
    const Topology* topology() const { return &top; }
    const Block* GetLeafBlock(veng::NodeHandle) const { return nullptr; }
    const Tree::Node* LookupNode(veng::NodeHandle) const { return nullptr; }
  } tree;
  unsigned errors = 0, after = 0;
  auto reducer = veng::MakeSparseTreeReducer<bool>(tree,
      [](const Block&) { return true; }, [](bool a, bool b) { return a || b; },
      [&](veng::TreeReduceError, veng::NodeHandle) { ++errors; return false; },
      veng::NeverStopTreeReduction{}, [&](veng::NodeHandle, bool) { ++after; });
  for (unsigned repeat = 0; repeat < 2; ++repeat) {
    Check(!reducer.Reduce(veng::NodeHandle::Leaf(99)), "missing leaf accepted");
    Check(!reducer.Reduce(veng::NodeHandle::Internal(99)), "missing node accepted");
  }
  Check(errors == 2 && after == 2 && reducer.CachedNodeCount() == 2, "hole cache or after effects changed");
}
void ExternalMemo() {
  Tree tree; Block block; block.Fill(1); const auto one=tree.CreateLeaf(block);
  block.Fill(0); const auto zero=tree.CreateLeaf(block);
  const auto sub=tree.BuildInternal(std::array<veng::NodeHandle,4>{one,zero,one,zero});
  const auto root=tree.BuildInternal(std::array<veng::NodeHandle,4>{sub,sub,sub,sub});
  std::unordered_map<uint32_t,int> external;
  unsigned maps=0,after=0; bool fail=true;
  auto reducer=veng::MakeExternallyMemoizedTreeReducer<int>(tree,
      [&](const Block& value) {
        if(fail && value[0]==0)throw std::runtime_error("external retry");
        ++maps;return value[0];
      }, [](int a,int b){return a+b;}, veng::RejectTreeReduceError<int>{},
      veng::NeverStopTreeReduction{},
      [&](veng::NodeHandle h,int result){++after;external.emplace(h.GetRaw(),result);},
      [&](veng::NodeHandle h)->std::optional<int>{
        if(!h.IsValid())return 17;
        const auto found=external.find(h.GetRaw());
        if(found!=external.end())return found->second;
        return std::nullopt;
      });
  Check(reducer.Reduce(veng::NodeHandle::Invalid())==17 && after==0,"shortcut did not precede validation");
  Throws([&]{reducer.Reduce(root);},"external retry");
  Check(external.size()==1 && maps==1 && reducer.CachedNodeCount()==0,"failed external fold duplicated local cache or lost descendant");
  fail=false;
  Check(reducer.Reduce(root)==8 && maps==2 && after==4 && external.size()==4,"external memo changed multiplicity or completion effects");
  Check(reducer.Reduce(root)==8 && maps==2 && after==4 && reducer.CachedNodeCount()==0,"external cache hit repeated work");
  // Check explicit Tree arguments.
  auto original=veng::MakeSparseTreeReducer<int,Tree>(tree,[](const Block& b){return b[0];},[](int a,int b){return a+b;});
  Check(original.Reduce(root)==8,"existing factory template order changed");
}
}
int main() {
  try { Imports(); ResolvedHandles(); Summaries(); SparseHoles(); ExternalMemo();
    std::cout << "mapped imports, budgets, bounded-cache cycles, sparse full/early folds, sidecars and retry passed\n";
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
