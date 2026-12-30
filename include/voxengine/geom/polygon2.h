#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

namespace veng {
// Half-open crossings include the lower and left sides of a rectangle.
inline bool PointInPolygon(const std::vector<std::array<double, 2>>& points, double x, double y) {
  if (points.size() < 3)
    return false;
  bool inside = false;
  for (std::size_t index = 0, previous = points.size() - 1; index < points.size();
       previous = index++) {
    const auto& first = points[previous];
    const auto& second = points[index];
    if ((first[1] > y) == (second[1] > y))
      continue;
    const double crossing =
        first[0] + (y - first[1]) * (second[0] - first[0]) / (second[1] - first[1]);
    if (x < crossing)
      inside = !inside;
  }
  return inside;
}

// Touching only an edge or corner does not intersect the open box.
inline bool SegmentIntersectsBoxInterior(const std::array<double, 2>& first,
                                         const std::array<double, 2>& second, double minX,
                                         double minY, double maxX, double maxY) {
  if ((std::max)(first[0], second[0]) < minX || (std::min)(first[0], second[0]) > maxX ||
      (std::max)(first[1], second[1]) < minY || (std::min)(first[1], second[1]) > maxY)
    return false;
  double low = 0.0, high = 1.0;
  for (int axis = 0; axis < 2; ++axis) {
    const double a = first[axis];
    const double b = second[axis];
    const double delta = b - a;
    const double lower = axis ? minY : minX;
    const double upper = axis ? maxY : maxX;
    if (delta == 0.0) {
      if (a < lower || a > upper)
        return false;
      continue;
    }
    double p = (lower - a) / delta;
    double q = (upper - a) / delta;
    if (p > q)
      std::swap(p, q);
    low = (std::max)(low, p);
    high = (std::min)(high, q);
    if (low >= high)
      return false;
  }
  const double middle = (low + high) * 0.5;
  const double x = first[0] + middle * (second[0] - first[0]);
  const double y = first[1] + middle * (second[1] - first[1]);
  return x > minX && x < maxX && y > minY && y < maxY;
}

// Clip one simple loop against an axis-aligned rectangle.
inline double PolygonBoxIntersectionArea(const std::vector<std::array<double, 2>>& points,
                                         double minX, double minY, double maxX, double maxY) {
  using Point = std::array<double, 2>;
  auto clipped = points;
  std::vector<Point> next;
  const auto clip = [&](int axis, double bound, bool keepGreater) {
    next.clear();
    if (clipped.empty())
      return;
    const auto coordinate = [axis](const Point& point) { return point[axis]; };
    const auto inside = [&](const Point& point) {
      return keepGreater ? coordinate(point) >= bound : coordinate(point) <= bound;
    };
    Point previous = clipped.back();
    bool previousInside = inside(previous);
    for (const Point& current : clipped) {
      const bool currentInside = inside(current);
      if (previousInside != currentInside) {
        const double first = coordinate(previous);
        const double second = coordinate(current);
        const double t = (bound - first) / (second - first);
        next.push_back({previous[0] + t * (current[0] - previous[0]),
                        previous[1] + t * (current[1] - previous[1])});
      }
      if (currentInside)
        next.push_back(current);
      previous = current;
      previousInside = currentInside;
    }
    clipped.swap(next);
  };
  clip(0, minX, true);
  clip(0, maxX, false);
  clip(1, minY, true);
  clip(1, maxY, false);
  if (clipped.size() < 3)
    return 0.0;
  double twiceArea = 0.0;
  for (std::size_t index = 0; index < clipped.size(); ++index) {
    const Point& first = clipped[index];
    const Point& second = clipped[(index + 1) % clipped.size()];
    twiceArea += first[0] * second[1] - first[1] * second[0];
  }
  return std::fabs(twiceArea) * 0.5;
}

}  // namespace veng
