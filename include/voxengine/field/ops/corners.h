#pragma once
#include <array>
#include <cstddef>
#include <cstdint>


namespace veng {

template <class Sample>
std::array<float, 8> AverageCubeCorners(Sample sample) {
  constexpr std::array<std::array<int, 3>, 8> corners{{
      {{0, 0, 0}},
      {{1, 0, 0}},
      {{1, 1, 0}},
      {{0, 1, 0}},
      {{0, 0, 1}},
      {{1, 0, 1}},
      {{1, 1, 1}},
      {{0, 1, 1}},
  }};
  std::array<float, 8> result{};
  for (size_t corner = 0; corner < corners.size(); ++corner) {
    const auto base = corners[corner];
    float value = 0.0f;
    for (int dx = 0; dx < 2; ++dx)
      for (int dy = 0; dy < 2; ++dy)
        for (int dz = 0; dz < 2; ++dz) {
          const size_t voxel = static_cast<size_t>(
              ((base[0] + dx) * 3 + base[1] + dy) * 3 + base[2] + dz);
          value = sample(voxel) + value;
        }
    result[corner] = value;
  }
  return result;
}

}  // namespace veng
