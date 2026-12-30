#include "sparse_check.hpp"
#include "voxengine/io/indexed_grid.h"
#include "voxengine/levelset/narrow_band.h"
#include "voxengine/field/ops/sparse.h"
#include <iostream>
#include <limits>
#include <sstream>

void RawBlock() {
  using namespace veng;
  Grid::Block block;
  VolumeBytes expected;
  volume_detail::Put(expected, uint8_t{0});
  for (uint32_t i = 0; i < Grid::Block::TOTAL_CELLS; ++i) {
    block[i] = i % 2 ? float(i) : -float(i);
    volume_detail::Put(expected, block[i]);
  }
  for (auto mode : {VolumeCompression::Raw, VolumeCompression::Adaptive})
    Check(volume_detail::Pack(block, mode) == expected, "raw VSG1 bytes");
  expected.resize(expected.size() - sizeof(float));
  Reject<std::runtime_error>([&] { volume_detail::Unpack<float>(expected, 4096); });
  volume_detail::Put(expected, std::numeric_limits<float>::infinity());
  Reject<std::runtime_error>([&] { volume_detail::Unpack<float>(expected, 4096); });
  block.Fill(std::numeric_limits<float>::infinity());
  Reject<std::invalid_argument>([&] { volume_detail::Pack(block, VolumeCompression::Adaptive); });
}

void UniformBlocks() {
  using namespace veng;
  Grid grid(1, 1);
  Grid::Block block;
  block.Fill(-0.0f);
  grid.SetBlock({0, 0, 0}, block);
  block[Grid::Block::TOTAL_CELLS - 1] = 0.0f;
  grid.SetBlock({1, 0, 0}, block);
  block.Fill(2.0f);
  grid.SetBlock({2, 0, 0}, block);

  std::stringstream stream;
  WriteSparseGrid(stream, grid);
  auto g = ReadSparseGrid<Grid>(stream);
  constexpr int s = Grid::Side;
  Check(std::signbit(g.Sample({s - 1, s - 1, s - 1})) &&
            std::signbit(g.Sample({2 * s - 1, s - 1, s - 2})) &&
            !std::signbit(g.Sample({2 * s - 1, s - 1, s - 1})) && g.Sample({2 * s, 0, 0}) == 2,
        "run boundaries");
}

void SharedDictionary() {
  using namespace veng;
  Grid::Block block;
  block.Fill(3);
  Grid grid;
  grid.SetBlock({0, 0, 0}, block);
  grid.SetBlock({1, 0, 0}, block);
  std::stringstream file;
  WriteSparseGrid(file, grid);
  IndexedGrid3<Grid> view(file, 1);
  Check(view.BlockCount() == 2 && view.Sample({}) == 3 && view.Sample({Grid::Side, 0, 0}) == 3 &&
            view.Reads() == 1,
        "shared dictionary cache");
  Reject<std::length_error>([&] { IndexedGrid3<Grid> limited(file, 1, 1); });
}

int main() try {
  using namespace veng;
  RawBlock();
  UniformBlocks();
  SharedDictionary();
  auto solid = SphereSdf<Grid>({1.25, -1, 0}, 18, 1, 4);
  const NarrowBand3<Grid> band(solid, 1.5f);
  Check(band.BandSamples() < solid.ActiveCount() / 2 && band.InteriorRuns() > 0, "compact band");
  auto expanded = band.Expand();
  solid.ForEachActive([&](P p, float v) {
    const auto expected = std::clamp(v, -1.5f, 1.5f);
    Check(band.Sample(p) == expected && expanded.Sample(p) == expected, "interior run sign");
  });
  Reject<std::length_error>([&] { band.Expand(band.BandSamples()); });
  Reject<std::invalid_argument>([&] { NarrowBand3<Grid> tooWide(solid, 5); });

  std::stringstream io;
  WriteSparseGrid(io, solid);
  IndexedGrid3<Grid> lazy(io, 2);
  Check(lazy.Reads() == 0 && lazy.BlockCount() == solid.BlockCount(), "no eager decode");
  Check(lazy.Sample({999, 0, 0}) == 4 && lazy.Reads() == 0, "absent tile");
  for (int x : {0, 8, 1, 16, 0, 8})
    Check(lazy.Sample({x, 0, 0}) == solid.Sample({x, 0, 0}), "LRU read");
  Check(lazy.Reads() == 4 && lazy.CachedBlocks() == 2, "bounded LRU");
  solid.ForEachActive([&](P p, float v) { Check(lazy.Sample(p) == v, "random access"); });
  auto bytes = io.str();
  std::istringstream shortInput(bytes.substr(0, bytes.size() - 1));
  Reject<std::runtime_error>([&] { IndexedGrid3<Grid> bad(shortInput); });
  bytes[4] ^= 1;
  std::istringstream corrupt(bytes);
  IndexedGrid3<Grid> invalid(corrupt);
  P first{};
  bool found = false;
  solid.ForEachBlock([&](P k, const auto&) {
    if (!found) first = Grid::Origin(k);
    found = true;
  });
  Reject<std::runtime_error>([&] { invalid.Sample(first); });
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
