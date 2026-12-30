#include "demo.h"

#include <voxengine/tree/ops/tree_patch.h>

#include <array>
#include <string_view>

namespace {
using namespace demo;
using Tree = veng::NaryTree<Grid::Block>;
using Children = std::array<veng::NodeHandle, Tree::N>;

// One body-centred cell has eight diagonal struts and a drilled spherical joint.
veng::NodeHandle Cell(Tree& tree) {
  constexpr int s = Grid::Side;
  Children octants;
  for (unsigned slot = 0; slot < Tree::N; ++slot) {
    Grid::Block block;
    for (int i = 0; i < Grid::Layout::Cells; ++i) {
      const auto p = veng::BlockPoint3({}, i, s);
      const auto axis = [&](int a) {
        return std::abs((p[a] + .5) / s - ((slot & (4u >> a)) ? 0. : 1.));
      };
      const double x = axis(0), y = axis(1), z = axis(2);
      const double t = (x + y + z) / 3;
      const double strut = std::hypot(x - t, y - t, z - t) - .19;
      const double hub = std::hypot(x, y, z) - .55;
      const double bore = .205 - std::min({std::hypot(x, y), std::hypot(y, z), std::hypot(x, z)});
      const double corner = std::hypot(1 - x, 1 - y, 1 - z) - .37;
      block[i] = Band(s * std::min(corner, std::max(bore, std::min(strut, hub))));
    }
    octants[slot] = tree.CreateLeaf(block);
  }
  return tree.BuildInternal(octants);
}

veng::Volume3 Build(unsigned levels) {
  Tree original(veng::EmptyTreeTopologyTag{});
  auto root = Cell(original);
  for (unsigned level = 0; level < levels; ++level) {
    Children copies;
    copies.fill(root);
    root = original.BuildInternal(copies);
  }
  original.topology()->SetRootDirect(root);

  // Follow the high-X, low-Y, high-Z corner. Only the eight leaves of one cell change.
  veng::SparseTreePaths<Tree::N> paths;
  auto* corner = &paths;
  for (unsigned i = 0; i < levels; ++i) corner = &corner->EnsureChild(5);
  for (unsigned slot = 0; slot < Tree::N; ++slot) corner->MarkPath({slot});
  const auto nodes = original.topology()->NodeStorage().Size();
  const auto leaves = original.leafStorage().Size();
  const auto cut = veng::PatchTree(original, paths, [](const auto&, const auto&) {
    Grid::Block empty;
    empty.Fill(Outside);
    return empty;
  });
  Require(original.GetRoot() == root && original.SharesStorageWith(*cut), "snapshot lost");
  const auto added = cut->topology()->NodeStorage().Size() - nodes;
  const auto newLeaves = cut->leafStorage().Size() - leaves;
  Require(newLeaves == 1 && added == levels + 1, "unexpected edit cost");
  const uint64_t n = uint64_t{1} << levels;
  const uint64_t side = 2 * Grid::Side * n;
  std::cout << n * n * n << " cells, " << side << "^3 samples, " << side * side * side * sizeof(float)
            << " bytes per dense float field\n"
            << "Corner edit appended " << newLeaves << " leaf and " << added << " internal nodes\n";
  veng::VolumeBuilder3 builder;
  builder.metadata["name"] = "Body-centred truss";
  builder.AddTree("before", "intact", original, Outside);
  builder.AddTree("after", "surface", *cut, Outside);
  return builder.Build();
}

void Verify(const veng::Volume3& volume, unsigned levels) {
  const auto before = volume.GetField<float>("intact");
  const auto after = volume.GetField<float>("surface");
  const int hi = (2 * Grid::Side << levels) - 1;
  Require(before.Sample({hi, 0, hi}) < 0 && after.Sample({hi, 0, hi}) > 0, "corner edit lost");
  Require(after.Sample({0, 0, 0}) < 0 && after.Sample({hi, 0, hi - 2 * Grid::Side}) < 0,
          "an unselected occurrence changed");
  const auto& dag = after.Topology().dag;
  Require(dag.NodeStorage().Size() == 2 * levels + 1 && dag.GetLeafCount() <= Tree::N + 1,
          "DAG expanded after reload");
  // The path to the cut changes at every level. All seven siblings still share one subtree.
  auto h = dag.GetRoot();
  for (unsigned level = 0; level < levels; ++level) {
    const auto* node = dag.LookupNode(h);
    Require(node && node->GetChild(5) != node->GetChild(0), "missing cut branch");
    for (unsigned i = 1; i < Tree::N; ++i)
      if (i != 5) Require(node->GetChild(i) == node->GetChild(0), "sibling sharing lost");
    h = node->GetChild(5);
  }
  // Verify the complete small model without expanding the stress case.
  if (levels == 2) {
    const auto a = before.ToGrid(), b = after.ToGrid();
    const int edge = 2 * Grid::Side;
    a.ForEachActive([&](veng::Coord3i p, float value) {
      const bool removed = p[0] > hi - edge && p[1] < edge && p[2] > hi - edge;
      Require(b.Sample(p) == (removed ? Outside : value), "edit escaped the selected cell");
    });
    Require(b.ActiveCount() * 64 == a.ActiveCount() * 63, "expected exactly one missing cell");
  }
}
}  // namespace

int main(int argc, char** argv) {
  const bool stress = argc == 2 && std::string_view(argv[1]) == "--stress";
  const unsigned levels = stress ? 10 : 2;
  return demo::Run(
      argc, argv, "VoxEngine / DAG lattice", [=] { return Build(levels); },
      [=](const auto& v) { Verify(v, levels); }, {"intact", "surface", "Cut one cell"}, stress);
}
