#pragma once
#include <array>
#include <cstddef>
#include <cstdint>

namespace veng {
inline std::array<double, 3> RotateAxis3(std::array<double, 3> point,
                                         uint32_t axis, double cosine,
                                         double sine) {
  auto output = point;
  if (axis == 0) {
    output[1] = cosine * point[1] - sine * point[2];
    output[2] = sine * point[1] + cosine * point[2];
  } else if (axis == 1) {
    output[0] = cosine * point[0] + sine * point[2];
    output[2] = -sine * point[0] + cosine * point[2];
  } else {
    output[0] = cosine * point[0] - sine * point[1];
    output[1] = sine * point[0] + cosine * point[1];
  }
  return output;
}
template <std::size_t Dim, class Scalar, class Include>
void VisitTransformedBoxCorners(const std::array<Scalar, Dim>& minimum,
                                const std::array<Scalar, Dim>& maximum,
                                Include include) {
  for (uint32_t corner = 0; corner < (1u << Dim); ++corner) {
    std::array<double, Dim> point{};
    for (std::size_t axis = 0; axis < Dim; ++axis)
      point[axis] = static_cast<double>(
          (corner & (1u << (Dim - 1 - axis))) ? maximum[axis] : minimum[axis]);
    include(point);
  }
}
}  // namespace veng
