#include "sparse_check.hpp"
#include "voxengine/io/sparse_grid.h"
#include <sstream>
#include <string>

template <class T>
void RoundTrip() {
  using G = veng::SparseGrid3<T>;
  G grid(T(3), 0.125);
  typename G::Block block;
  block.Fill(T(1));
  grid.SetBlock({-100000, 0, 0}, block);
  for (uint32_t i = 0; i < G::Block::TOTAL_CELLS; ++i) block[i] = static_cast<T>(i % 29);
  grid.SetBlock({100000, 0, 0}, block);
  std::ostringstream raw, packed;
  veng::WriteSparseGrid(raw, grid, false);
  veng::WriteSparseGrid(packed, grid);
  const auto bytes = packed.str();
  Check(bytes.substr(0, 4) == "VSG1", "single-field signature");
  Check(bytes.size() < raw.str().size(), "RLE not selected");
  std::istringstream input(bytes);
  const auto loaded = veng::ReadSparseGrid<G>(input);
  Check(loaded.BlockCount() == 2 && loaded.ActiveCount() == grid.ActiveCount(), "size");
  grid.ForEachActive([&](P p, T v) { Check(loaded.Sample(p) == v, "cell mismatch"); });
  std::ostringstream again;
  veng::WriteSparseGrid(again, loaded);
  Check(bytes == again.str(), "nondeterministic output");
  std::istringstream stream(raw.str());
  int count = 0;
  veng::VisitSparseBlocks<G>(stream, [&](const G& m, P key, const auto& tile) {
    Check(m.BlockCount() == 0 && *grid.FindBlock(key) == tile, "streaming");
    ++count;
  });
  Check(count == 2, "stream count");
  std::istringstream partial(bytes);
  const auto left = veng::ReadSelectedBlocks<G>(partial, [](P key) { return key[0] < 0; });
  Check(
      left.BlockCount() == 1 && left.Sample({-800000, 0, 0}) == 1 && left.Sample({800000, 0, 0}) == 3,
      "select blocks");
  for (auto broken : {bytes.substr(0, 9), bytes.substr(0, bytes.size() - 1), bytes + "x"}) {
    std::istringstream in(broken);
    Reject<std::runtime_error>([&] { veng::ReadSparseGrid<G>(in); });
  }
  auto skipped = bytes;
  skipped[4] ^= 1;
  std::istringstream selected(skipped);
  const auto right = veng::ReadSelectedBlocks<G>(selected, [](P key) { return key[0] > 0; });
  Check(right.BlockCount() == 1 && *right.FindBlock({100000, 0, 0}) == block, "selected payload");
  std::istringstream full(skipped);
  Reject<std::runtime_error>([&] { veng::ReadSparseGrid<G>(full); });
  std::string corrupt = bytes;
  corrupt.back() ^= 1;
  std::istringstream damaged(corrupt), limited(bytes);
  Reject<std::runtime_error>([&] { veng::ReadSparseGrid<G>(damaged); });
  Reject<std::length_error>([&] { veng::ReadSparseGrid<G>(limited, 1); });
}
int main() {
  RoundTrip<float>();
  RoundTrip<double>();
  RoundTrip<int32_t>();
  RoundTrip<uint8_t>();
  veng::VolumeBuilder3 builder;
  builder.AddGrid("main", "first", Grid());
  builder.AddGrid("main", "second", Grid());
  std::stringstream multi;
  veng::WriteVolume(multi, builder.Build());
  Reject<std::invalid_argument>([&] { veng::ReadSparseGrid<Grid>(multi); });
  std::stringstream io;
  veng::WriteSparseGrid(io, Grid(5, 2));
  Check(veng::ReadSparseGrid<Grid>(io).OutsideValue() == 5, "empty file");
}
