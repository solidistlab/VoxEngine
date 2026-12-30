#include <voxengine/tree/ops/tree_neighborhood_transform.h>
#include <voxengine/tree/view/node_neighborhood.h>
#include <voxengine/tree/data/nary_tree.h>
#include <iostream>
#include <stdexcept>

namespace {
void Check(bool ok, const char* message) { if (!ok) throw std::runtime_error(message); }
template <std::size_t Dim>
void BoundaryOracle(bool periodic) {
  using Block = veng::LeafBlock<2, int, static_cast<uint32_t>(Dim)>;
  using Tree = veng::NaryTree<Block>;
  using Window = veng::TreeNodeNeighborhood<Dim>;
  Tree source(veng::EmptyTreeTopologyTag{}), output(veng::EmptyTreeTopologyTag{});
  std::array<veng::NodeHandle, Tree::N> children{};
  for (uint32_t c = 0; c < Tree::N; ++c) { Block b; b.Fill(static_cast<int>(c + 1)); children[c] = source.CreateLeaf(b); }
  const auto sourceRoot = source.BuildInternal(children);
  Window root;
  if (periodic) root.handles.fill(sourceRoot); else root.handles[Window::CENTER] = sourceRoot;
  const auto outputRoot = output.GetRoot();
  auto key = [](const Window& w, uint32_t levels) {
    std::array<uint32_t, Window::COUNT + 1> result{};
    for (std::size_t i = 0; i < Window::COUNT; ++i) result[i] = w.handles[i].GetRaw();
    result[Window::COUNT] = levels;
    return result;
  };
  const auto rootResult = veng::TransformTreeNeighborhoods(output, root, 1, key,
      [](const auto& values) { std::size_t h = 0; for (auto v : values) h = h * 31 + v; return h; },
      [](const Window& w, uint32_t) { return !w.handles[Window::CENTER].IsValid(); },
      [](const Window&, uint32_t levels) { return levels == 0; },
      [&](const Window& w, uint32_t, Tree& destination) {
        int sum = 0;
        for (std::size_t i = 0; i < Window::COUNT; ++i) {
          const auto* b = source.GetLeafBlock(w.handles[i]);
          sum += (b ? b->Data()[0] : -100) * static_cast<int>(i + 1);
        }
        Block b; b.Fill(sum); return destination.CreateLeaf(b);
      }, [&](const Window& w, uint32_t c, uint32_t) { return veng::DescendNodeNeighborhood<Dim>(source, w, c); });
  for (uint32_t child = 0; child < Tree::N; ++child) {
    int expected = 0;
    for (std::size_t slot = 0; slot < Window::COUNT; ++slot) {
      std::array<int, Dim> offset{};
      auto rest = slot;
      for (std::size_t axis = Dim; axis-- > 0;) { offset[axis] = static_cast<int>(rest % 3) - 1; rest /= 3; }
      bool outside = false;
      uint32_t cell = 0;
      for (std::size_t axis = 0; axis < Dim; ++axis) {
        const int x = static_cast<int>((child >> (Dim - 1 - axis)) & 1u) + offset[axis];
        outside = outside || x < 0 || x >= 2;
        cell = cell * 2 + static_cast<uint32_t>((x + 2) % 2);
      }
      expected += (!periodic && outside ? -100 : static_cast<int>(cell + 1)) * static_cast<int>(slot + 1);
    }
    const auto h = output.LookupNode(rootResult)->GetChild(child);
    Check(output.GetLeafBlock(h)->Data()[0] == expected, "periodic/outside boundary oracle mismatch");
  }
  Check(output.GetRoot() == outputRoot, "neighborhood traversal published a root");
}
void DeepSharedAndErrors() {
  using Block = veng::LeafBlock<2, int, 2>;
  using Tree = veng::NaryTree<Block>;
  Tree output(veng::EmptyTreeTopologyTag{});
  unsigned leaves = 0, visits = 0, hits = 0;
  const auto root = veng::TransformTreeNeighborhoods(output, 30u, 30,
      [](unsigned state, uint32_t) { return state; }, std::hash<unsigned>{},
      [](unsigned, uint32_t) { return false; }, [](unsigned, uint32_t levels) { return levels == 0; },
      [&](unsigned, uint32_t, Tree& destination) { ++leaves; Block b; b.Fill(7); return destination.CreateLeaf(b); },
      [](unsigned state, uint32_t, uint32_t) { return state - 1; }, veng::DefaultMultiTreeMetadata{},
      [&](veng::MultiTreeEvent e) { if (e == veng::MultiTreeEvent::Visit) ++visits; if (e == veng::MultiTreeEvent::CacheHit) ++hits; });
  Check(root.IsInternal() && leaves == 1 && visits == 121 && hits == 90, "deep shared traversal expanded logical volume");
  const auto oldRoot = output.GetRoot();
  const auto attempt = [&](bool cycle, bool throwLeaf) {
    return veng::TransformTreeNeighborhoods(output, 0, cycle ? 2u : 0u,
        [](int state, uint32_t) { return state; }, std::hash<int>{},
        [](int, uint32_t) { return false; }, [throwLeaf](int, uint32_t) { return throwLeaf; },
        [](int, uint32_t, Tree&) -> veng::NodeHandle { throw std::runtime_error("injected leaf failure"); },
        [](int state, uint32_t, uint32_t) { return state; });
  };
  for (unsigned mode = 0; mode < 3; ++mode) {
    bool failed = false;
    try { attempt(mode == 0, mode == 2); } catch (const std::exception&) { failed = true; }
    Check(failed && output.GetRoot() == oldRoot, "cycle/depth/leaf failure changed root");
  }
  unsigned builds = 0;
  const auto pruned = veng::TransformTreeNeighborhoods(output, 0, 0,
      [](int s, uint32_t) { return s; }, std::hash<int>{},
      [](int, uint32_t) { return true; }, [](int, uint32_t) { return true; },
      [&](int, uint32_t, Tree&) { ++builds; return root; }, [](int s, uint32_t, uint32_t) { return s; });
  Check(!pruned.IsValid() && builds == 0, "pruned state evaluated terminal callback");
}
}
int main() {
  try {
    BoundaryOracle<2>(false); BoundaryOracle<2>(true);
    BoundaryOracle<3>(false); BoundaryOracle<3>(true); DeepSharedAndErrors();
    std::cout << "2D/3D boundary oracles, deep sharing, pruning and failure ownership passed\n";
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
