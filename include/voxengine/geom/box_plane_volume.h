#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace veng {
template <class Vector>
double UnitBoxHalfspaceFraction(const Vector& normal, double constant,
                                double zeroTolerance) {
  const double coefficients[3] = {normal.x, normal.y, normal.z};
  double threshold = constant;
  std::array<double, 3> magnitudes{};
  size_t count = 0;
  for (double coefficient : coefficients) {
    if (coefficient < 0.0) threshold -= coefficient;
    if (std::fabs(coefficient) > zeroTolerance) {
      magnitudes[count++] = std::fabs(coefficient);
    }
  }
  if (count == 0) return threshold >= 0.0 ? 1.0 : 0.0;

  double sum = 0.0;
  for (uint32_t mask = 0; mask < (1u << count); ++mask) {
    double corner = 0.0;
    uint32_t bits = 0;
    for (size_t axis = 0; axis < count; ++axis) {
      if ((mask & (1u << axis)) == 0) continue;
      corner += magnitudes[axis];
      ++bits;
    }
    const double distance = std::max(threshold - corner, 0.0);
    const double term = count == 1   ? distance
                        : count == 2 ? distance * distance
                                     : distance * distance * distance;
    sum += (bits & 1u) != 0 ? -term : term;
  }
  double divisor = 1.0;
  for (size_t axis = 0; axis < count; ++axis) {
    divisor *= magnitudes[axis];
  }
  if (count >= 2) divisor *= 2.0;
  if (count == 3) divisor *= 3.0;
  return std::max(0.0, std::min(1.0, sum / divisor));
}
inline float UnitRectangleIntercept(float nx, float ny, float targetFraction,
                                    unsigned iterations, float zeroTolerance) {
  if (std::fabs(nx) < zeroTolerance) {
    return ny >= 0.0F ? ny * targetFraction : ny * (1.0F - targetFraction);
  }
  if (std::fabs(ny) < zeroTolerance) {
    return nx >= 0.0F ? nx * targetFraction : nx * (1.0F - targetFraction);
  }

  const float ax = std::fabs(nx);
  const float ay = std::fabs(ny);
  const float target = nx >= 0.0F ? targetFraction : 1.0F - targetFraction;
  float lower = 0.0F;
  float upper = ax + ay;
  float middle = 0.0F;
  for (unsigned iteration = 0; iteration < iterations; ++iteration) {
    middle = (lower + upper) * 0.5F;
    float area = 0.0F;
    if (std::fabs(middle) >= zeroTolerance) {
      const float square =
          static_cast<float>(static_cast<double>(middle) * middle);
      const float base =
          static_cast<float>(0.5 * static_cast<double>(square) / ax / ay);
      const float beyondX = std::max(middle - ax, 0.0F);
      const float beyondY = std::max(middle - ay, 0.0F);
      const float reciprocal = static_cast<float>(1.0 / square);
      const float xTerm = (beyondX * beyondX) * reciprocal;
      const float yTerm = (beyondY * beyondY) * reciprocal;
      area = static_cast<float>(static_cast<double>(base) *
                                (1.0 - static_cast<double>(xTerm) - yTerm));
      area = std::max(area, 0.0F);
    }
    if (area <= target) {
      lower = middle;
    } else {
      upper = middle;
    }
  }
  if (nx < 0.0F) {
    return ny < 0.0F ? -middle : ny - middle;
  }
  return ny < 0.0F ? middle + ny : middle;
}
template <class Lookup>
float BoxPlaneInterceptFromLookup(std::array<float, 3> components,
                                  bool complement, float zeroTolerance,
                                  float zeroValue, Lookup lookup) {
  const float length = std::sqrt(
      ((components[0] * components[0] + 0.0F) + components[1] * components[1]) +
      components[2] * components[2]);
  if (length <= zeroTolerance) return zeroValue;
  const float reciprocal = static_cast<float>(1.0 / length);
  for (float& component : components) component *= reciprocal;

  int signs[3];
  float magnitudes[3];
  for (int axis = 0; axis < 3; ++axis) {
    signs[axis] = ((components[axis] < 0.0F) != complement) ? -1 : 1;
    magnitudes[axis] = std::fabs(components[axis]);
  }

  std::array<size_t, 3> order = {0, 1, 2};

  if (magnitudes[order[1]] > magnitudes[order[0]])
    std::swap(order[0], order[1]);
  if (magnitudes[order[2]] > magnitudes[order[1]])
    std::swap(order[1], order[2]);
  if (magnitudes[order[1]] > magnitudes[order[0]])
    std::swap(order[0], order[1]);
  const float largest = magnitudes[order[0]];
  const float middle = magnitudes[order[1]];
  const float smallest = magnitudes[order[2]];

  const float scalar = lookup(smallest, middle, largest);
  float coordinates[3]{};
  for (size_t sortedAxis = 0; sortedAxis < order.size(); ++sortedAxis) {
    const size_t originalAxis = order[sortedAxis];
    const float value = scalar * magnitudes[originalAxis];
    coordinates[originalAxis] = signs[originalAxis] < 0 ? 1.0F - value : value;
  }
  return -(((components[0] * coordinates[0] + 0.0F) +
            components[1] * coordinates[1]) +
           components[2] * coordinates[2]);
}

}  // namespace veng
