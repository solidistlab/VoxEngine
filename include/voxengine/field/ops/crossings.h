#pragma once

#include <array>
#include <cstddef>
#include <type_traits>

namespace veng {

// The nonnegative endpoint owns the crossing. Read accepts one halo sample
// on each side. Coordinate maps a sample index to a unit-spaced axis.
template<class Read, class Valid, class Coordinate, class Emit>
void ForEachZeroCrossing(std::ptrdiff_t count, Read read, Valid valid,
                         Coordinate coordinate, Emit emit) {
  for (std::ptrdiff_t i = 0; i < count; ++i) {
    const auto center = read(i);
    using T = std::decay_t<decltype(center)>;
    static_assert(std::is_floating_point_v<T>);
    if (!(center >= T{0}) || !valid(center)) continue;
    const auto base = coordinate(i);
    for (const int side : {1, -1}) {
      const T neighbor = read(i + side);
      if (neighbor < T{0} && valid(neighbor)) {
        const T fraction = center / (center - neighbor);
        emit(i, side, side > 0 ? base + fraction : base - fraction);
      }
    }
  }
}

template<class T>
struct AxisCrossings3 {
  std::array<bool, 3> crossing{};
  std::array<T, 3> intercept{};
  int count = 0;
};

struct LinearCrossing {
  template<class T>
  bool operator()(T center, T neighbor, T& fraction) const {
    if (center * neighbor > T{0} || center == neighbor) return false;
    fraction = center / (center - neighbor);
    return true;
  }
};

// Signed offsets from the center, preferring the negative side on ties.
// A custom intersection policy can preserve application-specific arithmetic.
template<class T, class Read, class Valid, class Intersect = LinearCrossing>
AxisCrossings3<T> NearestAxisCrossings3(T center, Read read, Valid valid,
                                        Intersect intersect = {}) {
  static_assert(std::is_floating_point_v<T>);
  AxisCrossings3<T> result;
  for (int axis = 0; axis < 3; ++axis) {
    T best{};
    for (const int side : {-1, 1}) {
      const T neighbor = read(axis, side);
      T fraction{};
      if (!valid(neighbor) || !intersect(center, neighbor, fraction)) continue;
      if (result.crossing[axis] && best <= fraction) continue;
      best = fraction;
      result.intercept[axis] = side < 0 ? -fraction : fraction;
      result.crossing[axis] = true;
    }
    result.count += result.crossing[axis];
  }
  return result;
}

}  // namespace veng
