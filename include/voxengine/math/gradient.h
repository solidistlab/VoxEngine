#pragma once
#include <array>
namespace veng {
// Input order is z + 3*y + 9*x. Each kernel accumulates 27 samples in its own order.
inline std::array<float,3> OrderedFaceGradient27(const float* f) noexcept {
  const float v28 = (f[1] + f[0]) + f[2];
  float gx = f[3];
  gx = (((((((gx + v28) + f[4]) + f[5]) + f[6]) + f[7]) + f[8]) - f[18] - f[19] -
         f[20] - f[21] - f[22] - f[23] - f[24] - f[25] - f[26]) /
        18.0f;
  float gy = v28;
  gy = (((((((((((((gy + f[9]) + f[10]) + f[11]) + f[18]) + f[19]) + f[20]) -
               f[6]) -
              f[7]) -
             f[8]) -
            f[15]) -
           f[16]) -
          f[17]) -
         f[24] - f[25] - f[26]) /
        18.0f;
  float gz = ((((f[0] - f[2]) + f[3]) - f[5]) + f[6]) - f[8];
  gz = (((((((((((gz + f[9]) - f[11]) + f[12]) - f[14]) + f[15]) - f[17]) +
             f[18]) -
            f[20]) +
           f[21]) -
          f[23]) +
         f[24]) -
        f[26];
  gz /= 18.0f;

  return {gx,gy,gz};
}
inline std::array<float,3> PairwiseFaceGradient27(const float* f) noexcept {
  float gx = 0.0f, gy = 0.0f, gz = 0.0f;
  for (int dy = 0; dy < 3; ++dy) {
    for (int dz = 0; dz < 3; ++dz) {
      gx += f[0 * 9 + dy * 3 + dz] - f[2 * 9 + dy * 3 + dz];
    }
  }
  for (int dx = 0; dx < 3; ++dx) {
    for (int dz = 0; dz < 3; ++dz) {
      gy += f[dx * 9 + 0 * 3 + dz] - f[dx * 9 + 2 * 3 + dz];
    }
  }
  for (int dx = 0; dx < 3; ++dx) {
    for (int dy = 0; dy < 3; ++dy) {
      gz += f[dx * 9 + dy * 3 + 0] - f[dx * 9 + dy * 3 + 2];
    }
  }

  gx /= 18.0f;
  gy /= 18.0f;
  gz /= 18.0f;

  return {gx,gy,gz};
}
} // namespace veng
