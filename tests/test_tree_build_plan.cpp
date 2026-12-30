#include <voxengine/tree/data/nary_tree.h>
#include <voxengine/tree/ops/leaf_batches.h>
#include <voxengine/tree/ops/tree_build_plan.h>

#include <array>
#include <cstdint>
#include <stdexcept>
#include <thread>
#include <vector>

namespace {
void Check(bool ok) {
  if (!ok) throw std::runtime_error("tree plan invariant failed");
}

template <class Error, class F>
void Expect(F f) {
  try {
    f();
  } catch (const Error&) {
    return;
  }
  throw std::runtime_error("expected an exception");
}

struct Input {
  int key;
  int value;
};
using Plan = veng::TreeBuildPlan<Input, 4>;
using Ref = Plan::Ref;
using Handle = veng::NodeHandle;
using Tree = veng::NaryTree<veng::LeafBlock<2, int, 2>>;

const auto Run = [](std::size_t n, const auto& work) {
  std::vector<std::thread> threads;
  for (std::size_t i = 1; i < n; ++i) threads.emplace_back(work);
  work();
  for (auto& t : threads) t.join();
};

std::vector<Handle> Build(std::size_t workers) {
  Tree tree(veng::EmptyTreeTopologyTag{});
  const auto original = tree.GetRoot();
  Plan plan;
  const auto root = plan.ReserveNode();
  const auto child = plan.ReserveNode();
  std::array<Ref, 5> refs;
  const Input inputs[] = {{2, 5}, {1, 4}, {2, 6}, {1, 4}, {2, 8}};
  for (std::size_t i = 0; i < refs.size(); ++i) {
    const auto id = plan.ReserveNode();
    refs[i] = Ref::Pending(id);
    plan.SetLeaf(id, inputs[i]);
  }
  const auto shared = Ref::Pending(child);
  plan.SetChildren(root, {shared, refs[4], shared, Ref::Ready(Handle::Invalid())}, 2);
  plan.SetChildren(child, {refs[0], refs[1], refs[2], refs[3]}, 1);
  plan.SortLeaves([](Input a, Input b) { return a.key < b.key; });

  std::array<Tree::Block, 3> blocks;
  std::vector<int> order;
  std::vector<Handle> handles;
  struct Scratch {
    std::thread::id owner = std::this_thread::get_id();
  };
  veng::EvaluateLeafBatches<Scratch>(
      plan, {3, 2, workers}, Run,
      [&](Input x, std::size_t local, Scratch& scratch) {
        Check(scratch.owner == std::this_thread::get_id());
        blocks.at(local).Fill(x.value);
      },
      [&](Input x, std::size_t local) {
        Check(blocks.at(local)[0] == x.value && local == order.size() % 3);
        order.push_back(x.value);
        handles.push_back(tree.CreateLeaf(blocks[local]));
        return handles.back();
      });
  Check(order == std::vector<int>({4, 4, 5, 6, 8}));
  Check(handles[0] == handles[1]);

  auto build = [&](const auto& children) {
    handles.push_back(tree.BuildInternal(children));
    return handles.back();
  };
  const auto result = plan.Assemble(Ref::Pending(root), build);
  Check(handles.size() == 7 && tree.GetRoot() == original);
  const auto* top = tree.LookupNode(result);
  Check(top && top->GetChild(0) == top->GetChild(2));
  Check(!top->GetChild(3).IsValid());
  const auto* node = tree.LookupNode(top->GetChild(0));
  Check(node && node->GetChild(1) == node->GetChild(3));
  for (uint32_t i = 0; i < 4; ++i)
    Check((*tree.GetLeafBlock(node->GetChild(i)))[0] == inputs[i].value);
  Check(plan.Assemble(Ref::Pending(root), build) == result && handles.size() == 7);
  return handles;
}

void Failures() {
  Plan plan;
  int commits = 0;
  const auto commit = [&](Input, std::size_t) {
    ++commits;
    return Handle::Invalid();
  };
  const auto evaluate = [](Input x, std::size_t) {
    if (x.value == 6) throw std::domain_error("failed evaluation");
  };
  veng::EvaluateLeafBatches(plan, {4, 1, 3},
                            [](std::size_t, const auto&) { Check(false); },
                            evaluate, commit);
  for (int i = 0; i < 9; ++i) plan.SetLeaf(plan.ReserveNode(), {0, i});
  Expect<std::domain_error>([&] {
    veng::EvaluateLeafBatches(plan, {4, 1, 3}, Run, evaluate, commit);
  });
  Check(commits == 4);
  Expect<std::invalid_argument>([&] {
    veng::EvaluateLeafBatches(plan, {4, 0, 3}, Run, evaluate, commit);
  });
  plan.Clear();
  const auto id = plan.ReserveNode();
  Check(plan.LeafCount() == 0 && id == 0);
  plan.SetChildren(id, {Ref::Pending(id), {}, {}, {}});
  Expect<std::logic_error>([&] { plan.SetLeaf(id, {1, 2}); });
  Expect<std::logic_error>([&] {
    plan.Assemble(Ref::Pending(id), [](const auto&) { return Handle{}; });
  });
}

void Postorder() {
  using Binary = veng::TreeBuildPlan<double, 2, int>;
  Binary plan;
  const auto parent = plan.ReserveNode();
  const auto child = plan.ReserveNode();
  plan.SetChildren(child, {Binary::Ref::Ready(2), Binary::Ref::Ready(5)});
  plan.SetChildren(parent, {Binary::Ref::Pending(child), Binary::Ref::Ready(1)});
  Check(plan.Assemble(Binary::Ref::Pending(parent), [](const auto& c) {
    return c[0] * 10 + c[1];
  }) == 251);
}
}  // namespace

int main() {
  Check(Build(1) == Build(4));
  Postorder();
  Failures();
}
