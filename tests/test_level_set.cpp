#include "voxengine/levelset/base.h"
#include "voxengine/field/adapt/tree.h"
#include "voxengine/levelset/field.h"
#include "voxengine/math/rk2.h"

#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>
#include <optional>

namespace {
void Check(bool value, const char* message) { if (!value) throw std::runtime_error(message); }
template <typename F> void Reject(F function) {
  bool caught = false;
  try { function(); } catch (const std::invalid_argument&) { caught = true; }
  Check(caught, "invalid mathematical configuration accepted");
}
struct Header { uint32_t value = 0; };
using Block = veng::LeafBlock<4, float, 3, Header>;
using Node = veng::TopoNode<8, Header>;
using Tree = veng::NaryTree<Block, Node>;
using Spatial = veng::SpatialTree<Block, Node>;
using Backend = veng::TreeFieldView<Block, Node>;
using View = veng::LevelSetField<Backend>;
using Handle = veng::NodeHandle;
uint32_t Bits(float value) { uint32_t bits; std::memcpy(&bits, &value, 4); return bits; }

void ExistingTreeAndHeaders() {
  auto tree = std::make_shared<Tree>(veng::EmptyTreeTopologyTag{});
  Block negative, positive;
  negative.Fill(-2.0F); negative.header.value = 41;
  positive.Fill(3.0F); positive.header.value = 42;
  const auto a = tree->CreateLeaf(negative), b = tree->CreateLeaf(positive);
  Node root;
  root.header.value = 91;
  for (unsigned i = 0; i < 8; ++i) root.SetChild(i, i & 4 ? b : a);
  tree->topology()->SetRoot(tree->BuildInternal(root));
  Spatial source(tree, veng::GridDomain<3>{{-4, 0, 0}, 3});
  Backend field(source, veng::GridMetric<3>({1, 2, 3}), 20);
  View view(field, {4, 5, -20, 20});
  Check(field.ReadView().GetLeafBlock(a) == tree->GetLeafBlock(a), "leaf payload was copied");
  Check(field.ReadView().LookupNode(tree->GetRoot()) == tree->LookupNode(tree->GetRoot()), "node payload was copied");
  Check(field.ReadView().GetLeafBlock(a)->header.value == 41, "leaf header lost");
  Check(field.ReadView().LookupNode(tree->GetRoot())->header.value == 91, "node header lost");
  Check(view.Sample({-1, 1, 1}) == -2 && view.Sample({0, 1, 1}) == 3, "cross-block samples wrong");
  const auto neighbors = view.Around(veng::Coord3i{-1, 1, 1});
  Check(neighbors[13] == -2 && neighbors[22] == 3, "cross-block neighborhood wrong");
  Check(view.Sample({-5, 0, 0}) == 20, "outside value changed to an interface");
  Check(view.GetMetric().Spacing()[1] == 2, "metric lost");
  Backend otherField(source, veng::GridMetric<3>({1, 1, 1}), 20);
  View other(otherField, {4, 5, -20, 20},
             veng::LevelSetSign::PositiveInside);
  Check(view.IsInside(-2) && !view.IsInside(3) && other.IsInside(3), "sign policy wrong");
  Check(field.SharesStorageWith(otherField), "math metadata duplicated arenas");
  Check(view.Domain().min == source.GetDomainMin() && view.Domain().extent == 3, "domain changed");
}

void SnapshotLifetimeAndRawValues() {
  std::optional<View> captured;
  {
    auto tree = std::make_shared<Tree>(veng::EmptyTreeTopologyTag{});
    Block block; block.Fill(1.25F);
    block[0] = -0.0F;
    const uint32_t nan_bits = 0x7fc12345u;
    std::memcpy(&block[1], &nan_bits, 4);
    const auto root = tree->CreateLeaf(block);
    tree->topology()->SetRoot(root);
    Spatial source(tree, veng::GridDomain<3>{{0, 0, 0}, 2});
    captured.emplace(Backend(source, veng::GridMetric<3>({1, 1, 1}), 9.0F), View::Band(3, 3, -9, 9));
    Block changed; changed.Fill(7);
    tree->SetLeafBlock(root, changed);
    tree->topology()->SetRoot(Handle::Invalid());
  }
  Check(Bits(captured->Sample({0, 0, 0})) == 0x80000000u, "signed zero was rewritten");
  Check(Bits(captured->Sample({0, 0, 1})) == 0x7fc12345u, "NaN payload was rewritten");
  Check(captured->Sample({1, 1, 1}) == 1.25F, "source mutation or lifetime invalidated snapshot");
}

void TwoDimensionsAndSparseFill() {
  using B = veng::LeafBlock<4, double, 2>;
  using T = veng::NaryTree<B>;
  auto tree = std::make_shared<T>(veng::EmptyTreeTopologyTag{});
  B block; block.Fill(0.25);
  tree->topology()->SetRoot(tree->CreateLeaf(block));
  veng::SpatialTree<B> source(tree, veng::GridDomain<2>{{-4, -4}, 2});
  veng::TreeFieldView<B> field(source, veng::GridMetric<2>({0.5, 2}), 8);
  veng::LevelSetField<decltype(field)> view(field, {1, 1, -8, 8});
  Check(view.Sample({-3, -2}) == 0.25, "2D double tree sample wrong");
  Check(view.Sample({0, 0}) == 8, "2D domain bound wrong");
  auto empty = std::make_shared<Tree>(veng::EmptyTreeTopologyTag{});
  Spatial holes(empty, veng::GridDomain<3>{{0, 0, 0}, 3});
  View missing(Backend(holes, veng::GridMetric<3>({1, 1, 1}), 8), {2, 2, -8, 8});
  Check(missing.Sample({1, 1, 1}) == 8, "sparse hole became zero level");
}

void GlobalDomainAndPolicies() {
  auto tree = std::make_shared<Tree>(veng::EmptyTreeTopologyTag{});
  Block block; block.Fill(-1);
  auto root = tree->CreateLeaf(block);
  for (unsigned level = 0; level < 30; ++level) {
    std::array<Handle, 8> children; children.fill(root);
    root = tree->BuildInternal(children);
  }
  tree->topology()->SetRoot(root);
  Spatial source(tree, veng::GridDomain<3>{{INT32_MIN, INT32_MIN, INT32_MIN}, 32});
  View view(Backend(source, veng::GridMetric<3>({1, 1, 1}), 9), {2, 3, -8, 9});
  Check(view.Sample({INT32_MIN, INT32_MIN, INT32_MIN}) == -1, "global minimum wrong");
  Check(view.Sample({INT32_MAX, INT32_MAX, INT32_MAX}) == -1, "global maximum wrong");
  Check(view.Sample({int64_t{INT32_MAX} + 1, 0, 0}) == 9, "exclusive global endpoint overflowed");
  Check(view.GetBand().Contains(-2) && view.GetBand().Contains(3), "band endpoints wrong");
  Check(!view.GetBand().Contains(9) && view.GetBand().IsFar(-8), "far policy wrong");
  Check(!view.GetBand().Contains(std::numeric_limits<float>::quiet_NaN()), "NaN selected as active");
  Reject([] { veng::GridMetric<3> metric({1, 0, 1}); });
  Reject([] { veng::GridMetric<2> metric({1, std::numeric_limits<double>::infinity()}); });
  Reject([] { View::Band band(2, 3, -2, 9); });
  Reject([] { View::Band band(-1, 3, -8, 9); });
  Reject([&] { View bad(Backend(source, veng::GridMetric<3>({1, 1, 1}), std::numeric_limits<float>::infinity()), {2, 3, -8, 9}); });
}

void Rk2MathematicsAndPolicies() {
  std::array<double, 1> initial{3}, rhs{-6}, first{}, second{};
  veng::RungeKutta2Stage1(initial.begin(), initial.end(), rhs.begin(), 0.1, first.begin());
  Check(std::fabs(first[0] - 2.4) < 1e-14, "Euler stage wrong");
  rhs[0] = -2 * first[0];
  veng::RungeKutta2Stage2(initial.begin(), initial.end(), rhs.begin(), first.begin(), 0.1, second.begin());
  Check(std::fabs(second[0] - 2.46) < 1e-14, "SSP RK2 stage wrong");
  std::array<float, 3> values{1, 3, 7}, flux{2, 2, 2}, output{};
  int finalizations = 0;
  veng::RungeKutta2Stage1(values.begin(), values.end(), flux.begin(), 0.5F, output.begin(),
      [](float value) { return value < 3; },
      [&](float value) { ++finalizations; return value + 10; });
  Check(output == std::array<float, 3>{12, 13, 17} && finalizations == 3, "policy boundary wrong");
  veng::RungeKutta2Stage1(values.begin(), values.end(), flux.begin(), 0.5F, values.begin());
  Check(values == std::array<float, 3>{2, 4, 8}, "exact in-place update wrong");
  veng::RungeKutta2Stage1(values.begin(), values.begin(), flux.begin(), 1.0F, output.begin(),
      [](float) -> bool { throw std::runtime_error("empty range read"); });
}
}  // namespace

int main() {
  ExistingTreeAndHeaders();
  SnapshotLifetimeAndRawValues();
  TwoDimensionsAndSparseFill();
  GlobalDomainAndPolicies();
  Rk2MathematicsAndPolicies();
  std::cout << "5 Level Set/RK2 groups passed\n";
}
