#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace veng {
template <class Vector, class Math, class Divide>
void NormalizeVector3Mixed(Vector& normal, Math math, Divide divide) {
  const auto x = math.Widen(normal[0]), y = math.Widen(normal[1]),
             z = math.Widen(normal[2]);
  auto squared = math.Multiply(x, x);
  squared = math.Add(squared, math.Multiply(y, y));
  squared = math.Add(squared, math.Multiply(z, z));
  const auto length = math.Round(math.SquareRoot(squared));
  if (!(length > 0.0F)) return;
  divide(normal, length);
}
inline float PlaneColumnHeight(float nx, float ny, float nz, float constant,
                               float px, float py, float parallelTolerance) {
  if (std::fabs(nz) >= parallelTolerance) {
    auto height =
        std::max(0.0F, std::min(1.0F, (constant - nx * px - ny * py) / nz));
    if (nz <= 0.0F) height = 1.0F - height;
    return height;
  }
  return nx * px + ny * py > constant ? 0.0F : 1.0F;
}
template <uint32_t Side, class SampleOffset, class Emit>
void SamplePlaneColumns(float nx, float ny, float nz, float constant,
                        float step, float parallelTolerance,
                        SampleOffset offset, Emit emit) {
  for (uint32_t x = 0; x < Side; ++x)
    for (uint32_t y = 0; y < Side; ++y) {
      const auto at = static_cast<std::size_t>(Side * x + y);
      const auto sample = offset(at);
      const float px = (static_cast<float>(x) + sample[0]) * step;
      const float py = (static_cast<float>(y) + sample[1]) * step;
      emit(at,
           PlaneColumnHeight(nx, ny, nz, constant, px, py, parallelTolerance));
    }
}
}  // namespace veng
