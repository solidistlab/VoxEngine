#include "voxengine/math/gaussian.h"

#include <cstring>
#include <limits>
#include <stdexcept>

using veng::GaussianNormalization;

// Full-grid reference with float samples and a double accumulator.
static void CheckKernel(int width, int height, double sigma, double ratio,
                        GaussianNormalization mode) {
  const double cutoff = ratio * sigma;
  const int span = static_cast<int>(cutoff + cutoff);
  const double exponent = 0.5 / (sigma * sigma);
  const double scale = 1.0 / (6.283185307179586 * sigma * sigma);
  std::vector<float> expected;
  double sum = 0.0;
  for (int x = 0; x < width; ++x) {
    for (int y = 0; y < height; ++y) {
      float value = 0.0f;
      if (x >= (width - span) / 2 && x <= (width + span) / 2 &&
          y >= (height - span) / 2 && y <= (height + span) / 2) {
        const float dx = static_cast<float>(x - width / 2);
        const float dy = static_cast<float>(y - height / 2);
        const float dx2 = dx * dx;
        const float dy2 = dy * dy;
        if (static_cast<double>(dx2 + dy2) <= cutoff * cutoff)
          value = static_cast<float>(
              std::exp(-(dx2 * exponent + dy2 * exponent)) * scale);
      }
      expected.push_back(value);
      sum += value;
    }
  }
  if (mode == GaussianNormalization::UnitSum) {
    const double factor = 1.0 / sum;
    for (auto& value : expected) value = static_cast<float>(value * factor);
  }
  const auto actual = veng::GaussianKernel2D(width, height, sigma, ratio, mode);
  if (actual.size() != expected.size() ||
      std::memcmp(actual.data(), expected.data(), expected.size() * sizeof(float)))
    throw std::runtime_error("Gaussian kernel bit mismatch");
}

int main() {
  for (auto mode : {GaussianNormalization::UnitSum, GaussianNormalization::Continuous}) {
    for (double sigma : {0.05, 0.25, 0.625, 1.1, 4.99999, 5.0, 5.00001, 12.0}) {
      CheckKernel(9, 6, sigma, 4.0, mode);
      CheckKernel(48, 55, sigma, 4.0, mode);
      CheckKernel(1, 11, sigma, 2.5, mode);
    }
  }
  const auto checkInvalid = [](std::size_t width, std::size_t height,
                               double sigma, double ratio) {
    try {
      veng::GaussianKernel2D(width, height, sigma, ratio, GaussianNormalization::UnitSum);
      throw std::runtime_error("invalid kernel parameters accepted");
    } catch (const std::invalid_argument&) {}
  };
  checkInvalid(0, 4, 1.0, 4.0);
  checkInvalid(3, 0, 1.0, 4.0);
  for (double invalid : {0.0, -1.0, std::numeric_limits<double>::infinity(),
                         std::numeric_limits<double>::quiet_NaN()}) {
    checkInvalid(3, 4, invalid, 4.0);
    checkInvalid(3, 4, 1.0, invalid);
  }
  try {
    veng::GaussianKernel2D((std::numeric_limits<std::size_t>::max)(), 2, 1.0,
                           4.0, GaussianNormalization::UnitSum);
    throw std::runtime_error("overflowing kernel size accepted");
  } catch (const std::length_error&) {}
}
