#pragma once

#include "voxengine/core/coord_types.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace veng {

/// An axis-aligned box starts empty. Any axis with min > max makes it empty.
template <typename T, uint32_t D>
class BoundingBox {
public:
  using CoordType = Coord<T, D>;

  CoordType min;
  CoordType max;

  BoundingBox() {
    for (uint32_t i = 0; i < D; ++i) {
      min[i] = std::numeric_limits<T>::max();
      max[i] = -std::numeric_limits<T>::max();
    }
  }

  BoundingBox(const CoordType& mn, const CoordType& mx) : min(mn), max(mx) {}

  explicit BoundingBox(const CoordType& pt) : min(pt), max(pt) {}

  bool IsEmpty() const {
    for (uint32_t i = 0; i < D; ++i) {
      if (min[i] > max[i])
        return true;
    }
    return false;
  }

  /// Includes boundary points.
  bool Contains(const CoordType& pt) const {
    for (uint32_t i = 0; i < D; ++i) {
      if (pt[i] < min[i] || pt[i] > max[i])
        return false;
    }
    return true;
  }

  bool Intersects(const BoundingBox& other) const {
    for (uint32_t i = 0; i < D; ++i) {
      if (min[i] > other.max[i] || max[i] < other.min[i])
        return false;
    }
    return true;
  }

  CoordType Size() const {
    CoordType result;
    for (uint32_t i = 0; i < D; ++i) {
      result[i] = max[i] - min[i];
    }
    return result;
  }

  CoordType Center() const {
    CoordType result;
    for (uint32_t i = 0; i < D; ++i) {
      result[i] = (min[i] + max[i]) / static_cast<T>(2);
    }
    return result;
  }

  T Diagonal() const {
    T sum = T(0);
    for (uint32_t i = 0; i < D; ++i) {
      T d = max[i] - min[i];
      sum += d * d;
    }
    return std::sqrt(sum);
  }

  BoundingBox& Expand(const CoordType& pt) {
    for (uint32_t i = 0; i < D; ++i) {
      min[i] = std::min(min[i], pt[i]);
      max[i] = std::max(max[i], pt[i]);
    }
    return *this;
  }

  BoundingBox& Merge(const BoundingBox& other) {
    for (uint32_t i = 0; i < D; ++i) {
      min[i] = std::min(min[i], other.min[i]);
      max[i] = std::max(max[i], other.max[i]);
    }
    return *this;
  }

  bool operator==(const BoundingBox& o) const { return min == o.min && max == o.max; }
  bool operator!=(const BoundingBox& o) const { return !(*this == o); }
};

using BBox2d = BoundingBox<double, 2>;

using BBox3d = BoundingBox<double, 3>;

}  // namespace veng
