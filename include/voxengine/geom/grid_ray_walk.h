#pragma once
#include <array>
#include <cmath>

namespace veng {
template <unsigned Side, class Hit>
bool TraceGridBlockRay(const std::array<double, 3>& blockMinimum,
                       const std::array<double, 3>& rayOrigin,
                       const std::array<double, 3>& rayDirection,
                       double kBoundsTolerance, Hit hit) {
  static_assert(Side >= 2 && Side % 2 == 0, "grid block requires an even side");
  const double half = double(Side) / 2.0;
  constexpr double kMaximum = 0x1.fffffffffffffp+1023;

  std::array<double, 3> centered{rayOrigin[0] - blockMinimum[0] - half,
                                 rayOrigin[1] - blockMinimum[1] - half,
                                 rayOrigin[2] - blockMinimum[2] - half};
  std::array<double, 3> entryTime{};
  for (int axis = 0; axis < 3; ++axis) {
    const double absolute = std::fabs(centered[axis]);
    if (absolute > half + kBoundsTolerance) {
      const double direction = rayDirection[axis];
      if ((centered[axis] > 0.0 && direction > -kBoundsTolerance) ||
          (centered[axis] < 0.0 && direction < kBoundsTolerance))
        return false;
      entryTime[axis] = (absolute - half) / std::fabs(direction);
    }
  }

  const double firstPairMaximum = std::fmax(entryTime[1], entryTime[0]);
  const double maximumEntry = std::fmax(entryTime[2], firstPairMaximum);
  int entryAxis = entryTime[0] < entryTime[1] ? 1 : 0;
  if (entryTime[2] > firstPairMaximum) entryAxis = 2;
  for (int axis = 0; axis < 3; ++axis)
    centered[axis] += rayDirection[axis] * maximumEntry;
  for (int axis = 0; axis < 3; ++axis)
    if (axis != entryAxis &&
        std::fabs(centered[axis]) > half + kBoundsTolerance)
      return false;

  std::array<int, 3> point{};
  std::array<double, 3> local{};
  for (int axis = 0; axis < 3; ++axis) {
    int floored =
        static_cast<int>(std::floor(centered[axis] + kBoundsTolerance));
    if (floored == int(Side / 2)) floored = int(Side / 2) - 1;
    point[axis] = floored + int(Side / 2);
    local[axis] = centered[axis] - static_cast<double>(floored) - 0.5;
  }

  for (;;) {
    if (hit(point)) return true;

    std::array<double, 3> crossing{kMaximum, kMaximum, kMaximum};
    for (int axis = 0; axis < 3; ++axis) {
      const double absolute = std::fabs(rayDirection[axis]);
      if (absolute > kBoundsTolerance) {
        const int directionSign = rayDirection[axis] > 0.0 ? 1 : -1;
        crossing[axis] =
            (0.5 - static_cast<double>(directionSign) * local[axis]) / absolute;
        if (crossing[axis] < kBoundsTolerance) crossing[axis] = 0.0;
      }
    }

    int axis = crossing[0] <= crossing[1] ? 0 : 1;
    if (crossing[axis] > crossing[2]) axis = 2;
    const double distance = crossing[axis];
    const int directionSign = rayDirection[axis] > 0.0 ? 1 : -1;
    point[axis] += directionSign;
    if (point[axis] < 0 || point[axis] >= int(Side)) return false;
    for (int coordinate = 0; coordinate < 3; ++coordinate)
      local[coordinate] += rayDirection[coordinate] * distance;
    local[axis] -= static_cast<double>(directionSign);
  }
}
template <unsigned Side, class Hit>
bool TraceGridBlockColumn(const std::array<double, 3>& blockMinimum,
                          const std::array<double, 3>& rayOrigin,
                          double kBoundsTolerance, Hit hit) {
  static_assert(Side >= 2 && Side % 2 == 0, "grid block requires an even side");
  const double half = double(Side) / 2.0;

  for (int axis = 0; axis < 2; ++axis) {
    const double centered = rayOrigin[axis] - blockMinimum[axis] - half;
    if (std::fabs(centered) > half + kBoundsTolerance) return false;
  }
  const double centeredZ = rayOrigin[2] - blockMinimum[2] - half;
  if (centeredZ < -half - kBoundsTolerance) return false;

  std::array<int, 3> point{};
  for (int axis = 0; axis < 2; ++axis) {
    point[axis] = static_cast<int>(
        std::floor(rayOrigin[axis] - blockMinimum[axis] + kBoundsTolerance));
    if (point[axis] == int(Side)) point[axis] = int(Side) - 1;
    if (point[axis] < 0 || point[axis] >= int(Side)) return false;
  }
  point[2] = centeredZ > half + kBoundsTolerance
                 ? int(Side) - 1
                 : static_cast<int>(std::floor(rayOrigin[2] - blockMinimum[2] +
                                               kBoundsTolerance));
  if (point[2] == int(Side)) point[2] = int(Side) - 1;
  if (point[2] < 0 || point[2] >= int(Side)) return false;

  for (; point[2] >= 0; --point[2]) {
    if (hit(point)) return true;
  }
  return false;
}

}  // namespace veng
