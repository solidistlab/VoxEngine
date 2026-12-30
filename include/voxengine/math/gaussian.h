#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>

namespace veng {

enum class GaussianNormalization { Continuous, UnitSum };

// X-major samples, centered at (width / 2, height / 2). Cutoff is in sigmas.
inline std::vector<float> GaussianKernel2D(
    std::size_t width, std::size_t height, double sigma, double cutoffRatio,
    GaussianNormalization normalization) {
  const double cutoff = cutoffRatio * sigma;
  if (!width || !height || !(sigma > 0.0) || !(cutoffRatio > 0.0) ||
      !std::isfinite(cutoff))
    throw std::invalid_argument("invalid Gaussian kernel parameters");
  if (width > std::vector<float>().max_size() / height)
    throw std::length_error("Gaussian kernel is too large");

  const double exponent = 0.5 / (sigma * sigma);
  const double scale = 1.0 / (6.283185307179586 * sigma * sigma);
  if (!std::isfinite(exponent) || !(scale > 0.0) ||
      scale > (std::numeric_limits<float>::max)())
    throw std::invalid_argument("Gaussian kernel scale out of range");

  const auto nx = static_cast<std::int64_t>(width);
  const auto ny = static_cast<std::int64_t>(height);
  const auto span = static_cast<std::int64_t>(
      (std::min)(cutoff + cutoff, 2.0 * static_cast<double>((std::max)(nx, ny))));
  const auto firstX = (std::max)(std::int64_t{0}, (nx - span) / 2);
  const auto firstY = (std::max)(std::int64_t{0}, (ny - span) / 2);
  const auto lastX = (std::min)(nx - 1, (nx + span) / 2);
  const auto lastY = (std::min)(ny - 1, (ny + span) / 2);
  std::vector<float> kernel(width * height, 0.0f);
  double sum = 0.0;
  for (auto x = firstX; x <= lastX; ++x) {
    const float dx = static_cast<float>(x - nx / 2);
    const float dx2 = dx * dx;
    for (auto y = firstY; y <= lastY; ++y) {
      const float dy = static_cast<float>(y - ny / 2);
      const float dy2 = dy * dy;
      // Round the distance and each sample to float before cutoff and summation.
      const float distance2 = dx2 + dy2;
      if (distance2 > cutoff * cutoff) continue;
      const float value = static_cast<float>(
          std::exp(-(dx2 * exponent + dy2 * exponent)) * scale);
      kernel[static_cast<std::size_t>(x * ny + y)] = value;
      sum += value;
    }
  }
  if (normalization == GaussianNormalization::UnitSum && sum != 1.0) {
    if (sum == 0.0) throw std::runtime_error("Gaussian kernel sum is zero");
    const double factor = 1.0 / sum;
    for (auto x = firstX; x <= lastX; ++x)
      for (auto y = firstY; y <= lastY; ++y) {
        auto& value = kernel[static_cast<std::size_t>(x * ny + y)];
        value = static_cast<float>(value * factor);
      }
  }
  return kernel;
}

}  // namespace veng
