#pragma once
#include <cmath>
#include <cstdint>

namespace veng {
// Radial DDA from the pixel center. Short segments may share a start across cells.
// Check Allowed before clipping. Error must throw on stalled progress.
template <class Allowed, class Segment, class Error>
double WalkCenteredGridRay2(double x, double y, double cosine, double sine,
                            double radius, double crossingTolerance,
                            Allowed allowed, Segment segment, Error error) {
  const double signX = cosine >= 0.0 ? 1.0 : -1.0,
               signY = sine >= 0.0 ? 1.0 : -1.0;
  const double absX = std::fabs(cosine), absY = std::fabs(sine);
  const double baseX = std::floor(x) + 0.5, baseY = std::floor(y) + 0.5;
  int32_t cellX = 0, cellY = 0;
  double start = 0.0, last = 0.0;
  while (start < radius) {
    double end = 0.0;
    if (absX == 0.0)
      end = static_cast<double>(cellY) + 0.5;
    else if (absY == 0.0)
      end = static_cast<double>(cellX) + 0.5;
    else
      end = std::fmin((static_cast<double>(cellY) + 0.5) / absY,
                      (static_cast<double>(cellX) + 0.5) / absX);
    const auto nextX =
        static_cast<int32_t>(std::floor(absX * end + 0.5 + crossingTolerance));
    const auto nextY =
        static_cast<int32_t>(std::floor(absY * end + 0.5 + crossingTolerance));
    if ((nextX == cellX && nextY == cellY) || start >= end) error();
    const double sampleX = baseX + static_cast<double>(cellX) * signX;
    const double sampleY = baseY + static_cast<double>(cellY) * signY;
    if (!allowed(sampleX, sampleY)) break;
    last = end;
    bool clipped = false;
    if (end > radius) {
      end = radius;
      last = end;
      clipped = true;
    }
    if (segment(start, end, sampleX, sampleY, clipped)) start = end;
    cellX = nextX;
    cellY = nextY;
  }
  return last;
}
template <class Result, class Classify>
Result FirstColumnValue(uint32_t count, bool reverse, Result missing,
                        Classify classify) {
  for (uint32_t step = 0; step < count; ++step) {
    const auto at = reverse ? count - 1 - step : step;
    if (auto value = classify(at)) return *value;
  }
  return missing;
}
}  // namespace veng
