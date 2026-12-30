#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace veng {

/// Spacing leaves grid indices unchanged. The caller defines units.
template <uint32_t Dim>
class GridMetric {
 public:
  explicit GridMetric(std::array<double, Dim> spacing) : spacing_(spacing) {
    for (const auto value : spacing_)
      if (!(value > 0.0) || !std::isfinite(value))
        throw std::invalid_argument("grid spacing must be finite and positive");
  }
  const std::array<double, Dim>& Spacing() const noexcept { return spacing_; }
 private:
  std::array<double, Dim> spacing_;
};

}  // namespace veng
