#pragma once

#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

#include "voxengine/field/adapt/sparse_grid.h"
#include "voxengine/io/vsg1.h"

namespace veng::renderer::detail {

struct Selection {
  enum Mode { Iso, Mask, Label } mode;
  double value = 0;

  float operator()(double x) const {
    if (mode == Mask) return x != 0 ? -1.f : 1.f;
    if (mode == Label) return x == value ? -1.f : 1.f;
    const double d = x - value;
    if (!std::isfinite(d) || std::abs(d) > std::numeric_limits<float>::max() ||
        (d != 0 && static_cast<float>(d) == 0))
      throw std::range_error("Isovalue offset outside the float32 display range");
    return static_cast<float>(d);
  }
};

using DisplayGrid = SparseGrid3<float>;

inline void CheckAlignment(const VolumeTopology3& a, const VolumeTopology3& b) {
  if (a.spacing != b.spacing || a.transform.Data() != b.transform.Data())
    throw std::invalid_argument("Comparison requires the same spacing and world transform");
}

template <class T>
DisplayGrid Project(const Volume3& volume, const std::string& name, Selection selection) {
  auto grid = volume.ProjectGrid<T, DisplayGrid>(name, selection);
  if (!(grid.OutsideValue() > 0))
    throw std::invalid_argument("The selection must leave the background outside the solid");
  return grid;
}

inline DisplayGrid ReadDisplayGrid(const Volume3& volume, const std::string& name,
                                   Selection selection) {
  const auto& type = volume.Info(name).type;
  if (type == "f32") return Project<float>(volume, name, selection);
  if (type == "f64") return Project<double>(volume, name, selection);
  if (type == "u8") return Project<uint8_t>(volume, name, selection);
  if (type == "i32") return Project<int32_t>(volume, name, selection);
  if (type == "u32") return Project<uint32_t>(volume, name, selection);
  if (type == "i16") return Project<int16_t>(volume, name, selection);
  if (type == "u16") return Project<uint16_t>(volume, name, selection);
  if (type == "i8") return Project<int8_t>(volume, name, selection);
  if (type == "bool") return Project<bool>(volume, name, selection);
  throw std::runtime_error("Unsupported display field type: " + type);
}

}  // namespace veng::renderer::detail
