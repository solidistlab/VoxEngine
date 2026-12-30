#include <voxengine/tree/view/child_window.h>
#include <voxengine/tree/view/node_neighborhood.h>
#include <voxengine/tree/data/nary_tree.h>
#include <iostream>
#include <stdexcept>

namespace {
void Check(bool ok, const char* message) { if (!ok) throw std::runtime_error(message); }
template <std::size_t Dim>
constexpr bool CheckParentGroups() {
  for (const auto& lookup : veng::kNeighborhoodChildLookups<Dim>) {
    std::array<bool, veng::TreeNodeNeighborhood<Dim>::COUNT> seen{};
    std::size_t count = 0;
    for (std::size_t slot = 0; slot < seen.size(); ++slot) {
      const auto parent = lookup.parent[slot];
      const auto group = lookup.parentGroup[slot];
      if (lookup.uniqueParents[group] != parent) return false;
      if (!seen[parent]) {
        if (group != count) return false;
        seen[parent] = true;
        ++count;
      }
    }
    if (count != lookup.uniqueParents.size()) return false;
  }
  return true;
}
static_assert(CheckParentGroups<2>());
static_assert(CheckParentGroups<3>());

template <std::size_t Dim>
void DenseGeometry() {
  using Block = veng::LeafBlock<2, uint32_t, static_cast<uint32_t>(Dim)>;
  using Tree = veng::NaryTree<Block>;
  using Window = veng::TreeNodeNeighborhood<Dim>;
  Tree tree(veng::EmptyTreeTopologyTag{});
  Window parents;
  for (std::size_t slot = 0; slot < Window::COUNT; ++slot) {
    std::array<unsigned, Dim> parentCoordinate{};
    auto rest = slot;
    for (std::size_t axis = Dim; axis-- > 0;) { parentCoordinate[axis] = static_cast<unsigned>(rest % 3); rest /= 3; }
    std::array<veng::NodeHandle, Tree::N> children{};
    for (uint32_t child = 0; child < Tree::N; ++child) {
      uint32_t value = 0;
      for (std::size_t axis = 0; axis < Dim; ++axis)
        value = value * 6 + 2 * parentCoordinate[axis] + ((child >> (Dim - 1 - axis)) & 1u);
      Block block; block.Fill(value + 1);
      children[child] = tree.CreateLeaf(block);
    }
    parents.handles[slot] = tree.BuildInternal(children);
  }
  for (bool missingCenter : {false, true}) {
    auto input = parents;
    if (missingCenter) input.handles[Window::CENTER] = veng::NodeHandle::Invalid();
    for (uint32_t child = 0; child < Tree::N; ++child) {
      const auto window = veng::DescendNodeNeighborhood<Dim>(tree, input, child);
      for (std::size_t slot = 0; slot < Window::COUNT; ++slot) {
        std::array<int, Dim> offsets{};
        auto rest = slot;
        for (std::size_t axis = Dim; axis-- > 0;) { offsets[axis] = static_cast<int>(rest % 3) - 1; rest /= 3; }
        uint32_t expected = 0;
        bool inMissing = missingCenter;
        for (std::size_t axis = 0; axis < Dim; ++axis) {
          const auto coordinate = 2 + static_cast<int>((child >> (Dim - 1 - axis)) & 1u) + offsets[axis];
          expected = expected * 6 + static_cast<uint32_t>(coordinate);
          inMissing = inMissing && coordinate >= 2 && coordinate < 4;
        }
        Check(window.handles[slot].IsValid() != inMissing, "sparse parent mapping changed");
        if (!inMissing)
          Check(tree.GetLeafBlock(window.handles[slot])->Data()[0] == expected + 1, "dense coordinate oracle mismatch");
      }
    }
  }
  Window early;
  Block block; block.Fill(5);
  const auto leaf = tree.CreateLeaf(block);
  early.handles[Window::CENTER] = leaf;
  bool rejected = false;
  try { veng::DescendNodeNeighborhood<Dim>(tree, early, 0); } catch (const std::runtime_error&) { rejected = true; }
  Check(rejected, "early leaf silently broadcast");
  const auto broadcast = veng::DescendNodeNeighborhood<Dim>(tree, early, 0,
      [](veng::NodeHandle h, uint32_t) { return h; });
  unsigned seen = 0;
  for (auto h : broadcast.handles) if (h.IsValid()) { Check(h == leaf, "custom early-leaf policy lost"); ++seen; }
  Check(seen != 0, "early-leaf policy never used");
  early.handles[Window::CENTER] = veng::NodeHandle::Internal(10000);
  rejected = false;
  try { veng::DescendNodeNeighborhood<Dim>(tree, early, 0); } catch (const std::runtime_error&) { rejected = true; }
  Check(rejected, "missing payload not rejected");
  const auto skipped = veng::DescendNodeNeighborhood<Dim>(tree, early, 0,
      veng::RejectEarlyNeighborhoodLeaf{}, veng::SkipMissingNeighborhoodNode{});
  for (auto h : skipped.handles) Check(!h.IsValid(), "missing payload policy not applied");
  rejected = false;
  try { veng::DescendNodeNeighborhood<Dim>(tree, early, Tree::N); } catch (const std::invalid_argument&) { rejected = true; }
  Check(rejected, "out-of-range child accepted");
}
void ChildWindows() {
  std::array<unsigned, 64> cells{};
  for (unsigned i = 0; i < cells.size(); ++i) cells[i] = i + 1;
  for (unsigned c = 0; c < 8; ++c) {
    const auto window = veng::GatherChildWindow(cells, c);
    std::array<unsigned, 64> written{};
    veng::ScatterChildWindow(c, window, [&](unsigned i, unsigned v) { written.at(i) = v; });
    unsigned touched = 0;
    for (unsigned i = 0; i < 27; ++i) {
      const auto x = c / 4 + i / 9, y = c / 2 % 2 + i / 3 % 3, z = c % 2 + i % 3;
      const auto j = x * 16 + y * 4 + z;
      Check(window[i] == j + 1 && written[j] == j + 1, "window coordinate");
    }
    for (auto value : written) touched += value != 0;
    Check(touched == 27, "window spill");
  }
}

template<std::size_t Dim>
void Prepared() {
  std::array<int, veng::TreeNodeNeighborhood<Dim>::COUNT> parent{};
  for (unsigned i = 0; i < parent.size(); ++i) parent[i] = static_cast<int>(i);
  unsigned calls = 0;
  const auto resolve = [&](int value) { ++calls; return value * 8; };
  const auto prepared = veng::PrepareNodeNeighborhood<Dim>(parent, resolve);
  Check(calls == parent.size(), "prepared parent count");
  const auto select = [](int value, unsigned, unsigned c) { return value + static_cast<int>(c); };
  for (unsigned c = 0; c < (1u << Dim); ++c) {
    for (std::size_t missing = 0; missing <= parent.size(); ++missing) {
      const auto enabled = [&](std::size_t slot) { return slot != missing; };
      auto a = parent, b = parent;
      a.fill(-1);
      b.fill(-1);
      calls = 0;
      veng::DescendPreparedNeighborhood<Dim>(prepared, c, enabled, select, a);
      veng::DescendGroupedNeighborhood<Dim>(parent, c, resolve, enabled, select, b);
      Check(a == b && calls <= (1u << Dim), "group reuse");
      const auto& map = veng::kNeighborhoodChildLookups<Dim>[c];
      for (unsigned i = 0; i < a.size(); ++i)
        Check(a[i] == (enabled(i) ? map.parent[i] * 8 + map.child[i] : -1), "output gating");
    }
  }
}
}
int main() {
  try {
    static_assert(veng::TreeNodeNeighborhood<2>::Index(1, 1) == 4);
    static_assert(veng::TreeNodeNeighborhood<3>::Index(1, 1, 1) == 13);
    ChildWindows(); Prepared<2>(); Prepared<3>();
    DenseGeometry<2>(); DenseGeometry<3>();
    std::cout << "2D/3D dense geometry, child slots, sparse parents and terminal policies passed\n";
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
