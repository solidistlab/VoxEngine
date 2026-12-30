#pragma once
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace veng {
template <class Point>
inline double OrientedPlaneSign(const Point& point, const Point& start,
                                const Point& normal) {
  const double constant = -(start[0] * normal[0] + 0.0 + start[1] * normal[1] +
                            start[2] * normal[2]);
  return point[0] * normal[0] + 0.0 + point[1] * normal[1] +
         point[2] * normal[2] + constant;
}
template <class Point>
inline double PointDistanceSquared(const Point& left, const Point& right) {
  const double dx = left[0] - right[0];
  const double dy = left[1] - right[1];
  const double dz = left[2] - right[2];
  return dx * dx + dy * dy + dz * dz;
}
template <class Point, class Bounds>
inline bool PointInsideBounds(const Bounds& bounds, const Point& point) {
  for (size_t axis = 0; axis < 3; ++axis)
    if (point[axis] < bounds.minimum[axis] ||
        point[axis] > bounds.maximum[axis])
      return false;
  return true;
}
template <class Edge, class Bounds>
bool ClipUnitParameterEdge(Edge& edge, const Bounds& bounds,
                           double multiplyScale, double divideScale) {
  using Point = std::decay_t<decltype(edge.first)>;
  Point direction{edge.second[0] - edge.first[0],
                  edge.second[1] - edge.first[1],
                  edge.second[2] - edge.first[2]};
  const double length =
      std::sqrt(std::pow(direction[0], 2.0) + std::pow(direction[1], 2.0) +
                std::pow(direction[2], 2.0));
  if (length == 0.0) return false;
  for (double& value : direction) value /= length;

  const Point originalFirst = edge.first;
  const Point originalSecond = edge.second;
  std::array<Point*, 2> endpoints{&edge.first, &edge.second};
  std::array<double, 8> tested{0.0, 1.0};
  size_t testedCount = 2;
  size_t accepted = 0;
  for (Point* endpoint : endpoints) {
    if (PointInsideBounds(bounds, *endpoint)) {
      ++accepted;
      continue;
    }
    bool replaced = false;
    for (size_t axis = 0; axis < 3 && !replaced; ++axis) {
      if (direction[axis] == 0.0) continue;
      for (size_t side = 0; side < 2 && !replaced; ++side) {
        const double boundary =
            side == 0 ? bounds.minimum[axis] : bounds.maximum[axis];
        double parameter = (boundary - originalFirst[axis]) / direction[axis] *
                           multiplyScale * divideScale;
        if (parameter < 0.0 || parameter > 1.0) continue;
        bool duplicate = false;
        for (size_t i = 0; i < testedCount; ++i)
          duplicate = duplicate || tested[i] == parameter;
        if (duplicate) continue;
        tested[testedCount++] = parameter;
        Point candidate{originalFirst[0] + direction[0] * parameter,
                        originalFirst[1] + direction[1] * parameter,
                        originalFirst[2] + direction[2] * parameter};
        if (PointInsideBounds(bounds, candidate)) {
          *endpoint = candidate;
          ++accepted;
          replaced = true;
        }
      }
    }
  }
  return accepted == 2;
}
template <class Point, class Bounds, class Edge, class Clip>
bool IntersectTrianglePlane(const float* triangle, const Point& origin,
                            const Point& start, const Point& normal,
                            const Bounds& bounds, Edge& edge,
                            double minimumSquared, Clip clip) {
  std::array<Point, 3> vertices{};
  std::array<double, 3> signs{};
  for (size_t i = 0; i < 3; ++i) {
    vertices[i] = {origin[0] + static_cast<double>(triangle[3 * i]),
                   origin[1] + static_cast<double>(triangle[3 * i + 1]),
                   origin[2] + static_cast<double>(triangle[3 * i + 2])};
    signs[i] = OrientedPlaneSign(vertices[i], start, normal);
  }
  std::array<Point, 3> intersections{};
  size_t count = 0;
  for (size_t i = 0; i < 3; ++i) {
    const size_t j = (i + 1) % 3;
    if (signs[i] == 0.0) intersections[count++] = vertices[i];
    if ((signs[i] < 0.0 && signs[j] > 0.0) ||
        (signs[i] > 0.0 && signs[j] < 0.0)) {
      const Point delta{vertices[j][0] - vertices[i][0],
                        vertices[j][1] - vertices[i][1],
                        vertices[j][2] - vertices[i][2]};
      const double numerator = (start[0] - vertices[i][0]) * normal[0] + 0.0 +
                               (start[1] - vertices[i][1]) * normal[1] +
                               (start[2] - vertices[i][2]) * normal[2];
      const double denominator = delta[0] * normal[0] + 0.0 +
                                 delta[1] * normal[1] + delta[2] * normal[2];
      const double t = numerator / denominator;
      intersections[count++] = {
          vertices[i][0] + t * (vertices[j][0] - vertices[i][0]),
          vertices[i][1] + t * (vertices[j][1] - vertices[i][1]),
          vertices[i][2] + t * (vertices[j][2] - vertices[i][2])};
    }
    if (count == intersections.size()) break;
  }
  if (count < 2) return false;
  edge = {intersections[0], intersections[1]};
  if (PointDistanceSquared(edge.first, edge.second) <= minimumSquared &&
      count == 3)
    edge = {intersections[1], intersections[2]};
  if (PointDistanceSquared(edge.first, edge.second) <= minimumSquared)
    return false;
  return clip(edge, bounds);
}

template <class Emit>
bool FirstTriangleRayHit(const float* triangles, int32_t triangleCount,
                         const std::array<double, 3>& voxelOrigin,
                         const std::array<double, 3>& rayOrigin,
                         const std::array<double, 3>& rayDirection,
                         double minimumDistance, double maximumFacing,
                         double minimumBarycentric, double maximumBarycentric,
                         Emit emit) {
  const std::array<double, 3> relativeOrigin{rayOrigin[0] - voxelOrigin[0],
                                             rayOrigin[1] - voxelOrigin[1],
                                             rayOrigin[2] - voxelOrigin[2]};

  for (int32_t triangle = 0; triangle < triangleCount; ++triangle) {
    const float* stored = triangles + 9 * triangle;
    const std::array<double, 3> p0{stored[0], stored[1], stored[2]};
    const std::array<double, 3> edge1{stored[3] - p0[0], stored[4] - p0[1],
                                      stored[5] - p0[2]};
    const std::array<double, 3> edge2{stored[6] - p0[0], stored[7] - p0[1],
                                      stored[8] - p0[2]};
    std::array<double, 3> normal{edge1[1] * edge2[2] - edge1[2] * edge2[1],
                                 edge2[0] * edge1[2] - edge1[0] * edge2[2],
                                 edge2[1] * edge1[0] - edge1[1] * edge2[0]};
    const std::array<double, 3> fromOrigin{p0[0] - relativeOrigin[0],
                                           p0[1] - relativeOrigin[1],
                                           p0[2] - relativeOrigin[2]};
    const double denominator = rayDirection[0] * normal[0] + 0.0 +
                               rayDirection[1] * normal[1] +
                               rayDirection[2] * normal[2];
    const double distance =
        (fromOrigin[0] * normal[0] + 0.0 + fromOrigin[1] * normal[1] +
         fromOrigin[2] * normal[2]) /
        denominator;
    if (!(distance >= minimumDistance)) continue;

    const double length =
        std::sqrt(normal[0] * normal[0] + 0.0 + normal[1] * normal[1] +
                  normal[2] * normal[2]);
    double facing = denominator;
    if (length > 0.0) {
      normal[0] /= length;
      normal[1] /= length;
      normal[2] /= length;
      facing = normal[0] * rayDirection[0] + 0.0 + normal[1] * rayDirection[1] +
               normal[2] * rayDirection[2];
    }
    if (!(facing <= maximumFacing)) continue;

    const std::array<double, 3> cross{
        rayDirection[1] * fromOrigin[2] - rayDirection[2] * fromOrigin[1],
        rayDirection[2] * fromOrigin[0] - fromOrigin[2] * rayDirection[0],
        rayDirection[0] * fromOrigin[1] - rayDirection[1] * fromOrigin[0]};
    const double u = -(edge2[0] * cross[0] + 0.0 + edge2[1] * cross[1] +
                       edge2[2] * cross[2]) /
                     denominator;
    if (!(u >= minimumBarycentric)) continue;
    const double v = (cross[0] * edge1[0] + 0.0 + cross[1] * edge1[1] +
                      cross[2] * edge1[2]) /
                     denominator;
    if (!(v >= minimumBarycentric && u + v <= maximumBarycentric)) continue;

    const std::array<double, 3> localPoint{p0[0] + u * edge1[0] + v * edge2[0],
                                           p0[1] + u * edge1[1] + v * edge2[1],
                                           p0[2] + u * edge1[2] + v * edge2[2]};
    emit(localPoint, normal);
    return true;
  }
  return false;
}
// The caller sets bounds and offsets for padded samples.
template<class Point,class Bounds>
bool PlaneIntersectsProjectedRegion(const Point& minimum,double edge,const Bounds& bounds,
    const Point& start,const Point& normal,double sampleOffset,double sampleHeight) {
  const double lowX=minimum[0]+sampleOffset,lowY=minimum[1]+sampleOffset;
  const double highX=lowX+edge,highY=lowY+edge;
  if(minimum[0]>bounds.maximum[0]||minimum[0]+edge<bounds.minimum[0]||
     minimum[1]>bounds.maximum[1]||minimum[1]+edge<bounds.minimum[1])return false;
  const Point corners[4]{{lowX,lowY,sampleHeight},{highX,lowY,sampleHeight},
    {lowX,highY,sampleHeight},{highX,highY,sampleHeight}};
  double low=OrientedPlaneSign(corners[0],start,normal),high=low;
  for(std::size_t i=1;i<4;++i){const auto sign=OrientedPlaneSign(corners[i],start,normal);
    low=std::min(low,sign);high=std::max(high,sign);}
  return low<=0.0&&high>=0.0;
}
}  // namespace veng
