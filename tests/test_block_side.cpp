#include "sparse_check.hpp"
#include "voxengine/field/ops/mesh.h"
#include "voxengine/field/ops/pyramid.h"
#include "voxengine/field/ops/stencil.h"
#include "voxengine/io/indexed_grid.h"
#include "voxengine/io/vsg1.h"
#include "voxengine/levelset/motion.h"
#include <sstream>

using namespace veng;
static_assert(SparseGrid3<>::Side == 8 && VolumeField3<float>::Side == 8);
static_assert(!ValidBlockSide3(0) && !ValidBlockSide3(3) && !ValidBlockSide3(2048));
static_assert(BlockDepth3(1) == 32 && BlockDepth3(4) == 30 && BlockDepth3(16) == 28);

template <uint32_t Side>
void GridChecks() {
  using G = SparseGrid3<float, Side>;
  constexpr int s = G::Side;
  G grid(0, 0.5);
  const P p{-s - 1, s - 1, 0};
  grid.Set(p, 7);
  grid.Set({-s, s, -1}, 9);
  Check(G::Key(p) == P{-2, 0, 0}, "negative key");
  Check(G::Offset(p) == (Side * Side - 1) * Side, "offset");
  std::size_t count = 0;
  grid.ForEachActive([&](P location, float value) {
    Check(grid.Sample(location) == value, "active position");
    ++count;
  });
  Check(count == 2, "active count");
  const auto mapped = MapSparse<SparseGrid3<double, 4>>(grid, [](float x) { return double(x); });
  Check(mapped.ActiveCount() == grid.ActiveCount() && mapped.Sample(p) == 7, "map across layouts");
  const auto shifted = ApplyStencil3(grid, 1, [](const auto& read) { return read(1, 1, -1); });
  Check(shifted.Sample(p) == 9, "halo corner");
  const auto smooth = FilterGrid3(grid, GridFilter3::Gaussian);
  Check(smooth.Sample(p) > 0 && smooth.Sample({-s, s, -1}) > 0, "stencil");
  const auto coarse = CoarsenGrid3(grid, CellAverage3{});
  Check(coarse.Sample({FloorDiv(p[0], 2), FloorDiv(p[1], 2), 0}) == 7.f / 8, "pyramid");
  for (bool compressed : {false, true}) {
    std::stringstream file;
    WriteSparseGrid(file, grid, compressed);
    Check(ReadSparseGrid<G>(file).Sample(p) == 7, "single-field VSG1 side");
    file.seekg(0);
    Check(ReadSparseGrid<Grid>(file).Sample(p) == 7, "single-field VSG1 re-tile");
    file.clear();
    file.seekg(0);
    IndexedGrid3<G> view(file, 1);
    Check(view.Sample(p) == 7 && view.Sample({-s, s, -1}) == 9, "single-field VSG1 indexed side");
  }
  const auto sphere = SphereSdf<G>({-0.4, 0.3, 0.1}, 2.1, 1, 1.4);
  const auto mesh = ExtractSurface(sphere);
  CheckClosedMesh(mesh);
  const auto reference = SphereSdf<Grid>({-0.4, 0.3, 0.1}, 2.1, 1, 1.4);
  Check(mesh.faces.size() == ExtractSurface(reference).faces.size(), "surface size");
  const auto a = EvolveSdf(sphere, 1, 0.6);
  const auto b = EvolveSdf(reference, 1, 0.6);
  Check(a.ActiveCount() == b.ActiveCount(), "motion support");
  a.ForEachActive([&](P index, float v) { Check(v == b.Sample(index), "motion"); });
}

template <uint32_t Side>
void Extremes() {
  SparseGrid3<int32_t, Side> grid;
  const P low{INT32_MIN, INT32_MAX, 0}, high{INT32_MAX, INT32_MIN, 0};
  grid.Set(low, 3);
  grid.Set(high, 4);
  VolumeBuilder3 builder;
  builder.AddGrid("full", "a", grid);
  std::stringstream file;
  WriteVolume(file, builder.Build());
  auto v = ReadVolume(file);
  Check(v.Topology("full").dag.GetDepth() == BlockDepth3(Side), "depth");
  Check(v.Sample<int32_t>("a", low) == 3 && v.Sample<int32_t>("a", high) == 4, "signed limits");
  auto round = v.LoadGrid<int32_t, Side>("a");
  Check(round.Sample(low) == 3 && round.Sample(high) == 4, "enumeration");
}

void Mixed() {
  SparseGrid3<float, 4> shape(1);
  SparseGrid3<int32_t, 4> labels;
  SparseGrid3<double, 16> temperature;
  for (int x : {-4, 0, 4, 8}) {
    shape.Set({x, 0, 0}, -1);
    labels.Set({x, 0, 0}, x % 8 ? 1 : 2);
    temperature.Set({x, 0, 0}, 300 + x);
  }
  VolumeBuilder3 builder;
  builder.AddGrid("small", "shape", shape);
  builder.AddGrid("small", "labels", labels);
  builder.AddGrid("large", "temperature", temperature);
  builder.AddReblockedGrid("other", "copy", shape, 32);
  Reject<std::invalid_argument>([&] { builder.AddGrid("small", "wrong", temperature); });
  auto stream = std::make_shared<std::stringstream>();
  WriteVolume(*stream, builder.Build());
  auto v = OpenVolume(stream);
  const auto f = v.GetField<float, 4>("shape");
  const auto t = v.GetField<double, 16>("temperature");
  Check(f.Topology().blockSide == 4 && t.Topology().blockSide == 16, "mixed sides");
  Check(f.Info().blockCount == 1 && f.Topology().dag.GetLeafCount() == 2, "shared signatures");
  Check(f.Sample({-4, 0, 0}) == -1 && t.Sample({-4, 0, 0}) == 296, "typed sampling");
  Check(v.LoadGrid<float, 2>("copy").Sample({8, 0, 0}) == -1, "reblocked");
  Check(v.GetField<float, 32>("copy").Sample({4, 0, 0}) == -1, "large leaf");
  Reject<std::invalid_argument>([&] { v.GetField<float>("shape"); });
  CheckClosedMesh(ExtractSurface(f));
  auto tree = f.ToTree();
  auto labelTree = v.GetField<int32_t, 4>("labels").ToTree(tree.topology());
  VolumeBuilder3 native;
  native.AddTree("small", "phi", tree, 1.f, f.Topology().blockOrigin);
  native.AddTree("small", "id", labelTree, 0, f.Topology().blockOrigin);
  auto restored = native.Build();
  Check(restored.Sample<int32_t>("id", {-4, 0, 0}) == 1 &&
            restored.Sample<int32_t>("id", {0, 0, 0}) == 2,
        "native shared non-default tree");
}

void LongRuns() {
  using G = SparseGrid3<uint8_t, 64>;
  auto block = std::make_unique<G::Block>();
  block->Fill(1);
  (*block)[G::Block::TOTAL_CELLS - 1] = 2;
  G grid;
  grid.SetBlock({}, *block);
  VolumeBuilder3 b;
  b.AddGrid("t", "long", grid);
  std::stringstream file;
  WriteVolume(file, b.Build());
  auto v = ReadVolume(file);
  Check(file.str().size() < 1024 && v.Sample<uint8_t>("long", {63, 63, 62}) == 1 &&
            v.Sample<uint8_t>("long", {63, 63, 63}) == 2,
        "VSG1 long run");
}
int main() {
  GridChecks<1>();
  GridChecks<2>();
  GridChecks<4>();
  GridChecks<8>();
  GridChecks<16>();
  Extremes<1>();
  Extremes<4>();
  Extremes<16>();
  Mixed();
  LongRuns();
}
