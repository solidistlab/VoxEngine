#pragma once
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include "voxengine/geom/iso_contour2.h"

namespace veng {
// Weights are positive inverse cell spacings.
inline float PointSegmentDistance2(float x, float y, const ContourSegment2& segment,
                                   const std::array<float, 2>& weights) {
  const float directionX = segment.second.x - segment.first.x;
  const float metricX = static_cast<float>(1.0 / weights[0]) / weights[0];
  const float metricY = static_cast<float>(1.0 / weights[1]) / weights[1];
  const float directionY = segment.second.y - segment.first.y;
  float residualX = x - segment.first.x;
  float residualY = y - segment.first.y;
  const float firstDot = (directionX * residualX) * metricX;
  const float secondDot = (directionY * residualY) * metricY;
  const float projection = (firstDot + 0.0F) + secondDot;
  if (projection > 0.0F) {
    const float firstSquared = (directionX * directionX) * metricX;
    const float secondSquared = (directionY * directionY) * metricY;
    const float lengthSquared = (firstSquared + 0.0F) + secondSquared;
    if (projection < lengthSquared) {
      const float parameter = projection / lengthSquared;
      residualX -= directionX * parameter;
      residualY -= directionY * parameter;
    } else {
      residualX -= directionX;
      residualY -= directionY;
    }
  }
  const float xSquared = (residualX * residualX) * metricX;
  const float ySquared = (residualY * residualY) * metricY;
  return std::sqrt((xSquared + 0.0F) + ySquared);
}

namespace detail {
template <typename Sample>
float SquareContourDistance(const Sample& sample, int cellX, int cellY, float pointX, float pointY,
                            float iso, float limit, const std::array<float, 2>& weights) {
  const std::array<float, 4> values{{sample(cellX, cellY), sample(cellX + 1, cellY),
                                     sample(cellX + 1, cellY + 1), sample(cellX, cellY + 1)}};
  std::uint32_t cellCase = 0;
  for (std::size_t corner = 0; corner < values.size(); ++corner) {
    if (values[corner] >= iso)
      cellCase |= 1u << corner;
  }
  const float center01 = (0.0F + values[0]) + values[3];
  const float center23 = center01 + values[1];
  const float center = (center23 + values[2]) * 0.25F;
  cellCase = SquareContourCase(cellCase, center, iso);
  float result = limit;
  for (const auto& record : kSquareCases[cellCase]) {
    if (record.marker == 2)
      continue;
    const ContourSegment2 segment{
        SquareEdgePoint(values, record.firstEdge, record.firstOrientation, iso),
        SquareEdgePoint(values, record.secondEdge, record.secondOrientation, iso)};
    const float candidate = PointSegmentDistance2(pointX, pointY, segment, weights);
    if (std::fabs(result) > std::fabs(candidate))
      result = candidate;
  }
  return result;
}
}  // namespace detail

// Local seed from five cells. Samples at or above iso are inside.
template <class Sample>
float InitialSignedDistance2(const Sample& sample, int x, int y, float iso, float limit,
                             std::array<float, 2> weights = {1, 1}) {
  const auto cell = [&](int dx, int dy) {
    return detail::SquareContourDistance(sample, x + dx, y + dy, static_cast<float>(-dx),
                                         static_cast<float>(-dy), iso, limit, weights);
  };
  const std::array<float, 5> candidates{cell(0, 0), cell(0, -1), cell(1, 0), cell(-1, 0),
                                        cell(0, 1)};
  float distance = candidates[0];
  for (float candidate : candidates)
    if (std::fabs(distance) > std::fabs(candidate))
      distance = candidate;
  return sample(x, y) >= iso ? -distance : distance;
}
}  // namespace veng
