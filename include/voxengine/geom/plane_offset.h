#pragma once
#include <array>


namespace veng {
template <class Math>
float TranslateCellPlaneOffset(float intercept,
                               const std::array<float, 3>& normal,
                               const std::array<float, 3>& cell, float center,
                               Math math) {
  float offset = 0.0f;
  for (unsigned axis = 0; axis < 3; ++axis)
    offset =
        math.Add(offset, math.Mul(normal[axis], math.Add(cell[axis], center)));
  return math.Sub(intercept, offset);
}

}  // namespace veng
