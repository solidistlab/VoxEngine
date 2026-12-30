#pragma once

#include <cstddef>
#include <cstdint>
#include <istream>
#include <memory>
#include <ostream>

#include "voxengine/io/vsg1.h"

namespace veng {

namespace volume_detail {
inline Volume3 BorrowVolume(std::istream& in) {
  return OpenVolume(std::shared_ptr<std::istream>(&in, [](std::istream*) {}));
}

template <class Grid>
auto OpenSingleField(std::istream& in) {
  const auto volume = BorrowVolume(in);
  return volume.GetField<typename Grid::Value, Grid::Side>(volume.SingleFieldName());
}
}  // namespace volume_detail

template <class Grid>
void WriteSparseGrid(std::ostream& out, const Grid& grid, bool compress = true) {
  VolumeBuilder3 builder;
  builder.AddGrid("main", "field", grid, {},
                  compress ? VolumeCompression::Adaptive : VolumeCompression::Raw);
  WriteVolume(out, builder.Build());
}

template <class Grid, class Visit>
Grid VisitSparseBlocks(std::istream& in, Visit visit, std::size_t maxBlocks = 1048576) {
  const auto field = volume_detail::OpenSingleField<Grid>(in);
  const Grid metadata(field.OutsideValue(), field.Spacing());
  field.ForEachBlock([&](Coord3i key, const auto& block) { visit(metadata, key, block); }, maxBlocks);
  return metadata;
}

template <class Grid, class Select>
Grid ReadSelectedBlocks(std::istream& in, Select select, std::size_t maxBlocks = 1048576) {
  const auto field = volume_detail::OpenSingleField<Grid>(in);
  Grid result(field.OutsideValue(), field.Spacing());
  auto block = std::make_unique<typename Grid::Block>();
  field.Topology().ForEachLeaf(
      [&](Coord3i key, uint32_t leaf) {
        const auto id = field.BlockId(leaf);
        if (id && select(key)) {
          field.ReadBlock(id, *block);
          result.SetBlock(key, *block);
        }
      },
      maxBlocks);
  return result;
}

template <class Grid>
Grid ReadSparseGrid(std::istream& in, std::size_t maxBlocks = 1048576) {
  const auto volume = volume_detail::BorrowVolume(in);
  return volume.LoadGrid<typename Grid::Value, Grid::Side>(volume.SingleFieldName(), maxBlocks);
}

}  // namespace veng
