#pragma once
#include <array>
#include <cmath>
#include <limits>
#include <utility>
namespace veng {
// Ray-cube test with absolute tolerance and deterministic entry-axis ties.
struct RayBoxInterval {
  double entry = -std::numeric_limits<double>::infinity();
  double exit = std::numeric_limits<double>::infinity();
  // Signed, one-based axis of the outward normal. Zero means no bounding face.
  int entryFace = 0, exitFace = 0;
  bool hit = false;

  double FirstHit() const { return entry >= 0 ? entry : exit; }

  std::array<double, 3> FirstNormal() const {
    const int face = entry >= 0 ? entryFace : exitFace;
    std::array<double, 3> normal{};
    if (face) normal[std::abs(face) - 1] = face < 0 ? -1.0 : 1.0;
    return normal;
  }
};

// Closed faces. Ties retain the lowest axis. A stationary ray inside the
// box has an unbounded interval and no finite surface hit.
inline RayBoxInterval IntersectRayBox(
    const std::array<double, 3>& origin, const std::array<double, 3>& direction,
    const std::array<double, 3>& low, const std::array<double, 3>& high,
    double parallelTolerance = 0.0) {
  RayBoxInterval result;
  for (int axis = 0; axis < 3; ++axis) {
    const double d = direction[axis];
    if (low[axis] > high[axis]) return {};
    if (d == 0.0 || std::abs(d) < parallelTolerance) {
      if (origin[axis] < low[axis] || origin[axis] > high[axis]) return {};
      continue;
    }
    double a = (low[axis] - origin[axis]) / d;
    double b = (high[axis] - origin[axis]) / d;
    if (d < 0.0) std::swap(a, b);
    const int face = d < 0.0 ? axis + 1 : -(axis + 1);
    if (a > result.entry) {
      result.entry = a;
      result.entryFace = face;
    }
    if (b < result.exit) {
      result.exit = b;
      result.exitFace = -face;
    }
    if (result.entry > result.exit) return {};
  }
  result.hit = result.exit >= 0.0;
  return result;
}

inline bool RayIntersectsCube(const std::array<double,3>& minimum,double edge,
    const std::array<double,3>& origin,const std::array<double,3>& direction,
    double tolerance) {
  const double halfEdge = edge * 0.5;
  std::array<double, 3> centered{
      origin[0] - minimum[0] - halfEdge,
      origin[1] - minimum[1] - halfEdge,
      origin[2] - minimum[2] - halfEdge};
  std::array<double, 3> entryTime{};
  for (int axis = 0; axis < 3; ++axis) {
    const double absolute = std::fabs(centered[axis]);
    if (absolute > halfEdge + tolerance) {
      if ((centered[axis] > 0.0 && direction[axis] > -tolerance) ||
          (centered[axis] < 0.0 && direction[axis] < tolerance))
        return false;
      entryTime[axis] =
          (absolute - halfEdge) / std::fabs(direction[axis]);
    }
  }
  const double firstPairMaximum = std::fmax(entryTime[1], entryTime[0]);
  const double maximumEntry = std::fmax(entryTime[2], firstPairMaximum);
  int entryAxis = entryTime[0] < entryTime[1] ? 1 : 0;
  if (entryTime[2] > firstPairMaximum) entryAxis = 2;
  for (int axis = 0; axis < 3; ++axis) {
    if (axis == entryAxis) continue;
    const double atEntry = centered[axis] + direction[axis] * maximumEntry;
    if (std::fabs(atEntry) > halfEdge + tolerance) return false;
  }
  return true;
}
inline bool NegativeAxisRayIntersectsCube(const std::array<double,3>& minimum,
    double edge,const std::array<double,3>& origin,std::size_t rayAxis,double tolerance) {
  for(std::size_t axis=0;axis<3;++axis) {
    if(axis==rayAxis) continue;
    const double centered=origin[axis]-minimum[axis]-edge*0.5;
    if(std::fabs(centered)>edge*0.5+tolerance) return false;
  }
  return origin[rayAxis]>=minimum[rayAxis]-tolerance;
}
} // namespace veng
