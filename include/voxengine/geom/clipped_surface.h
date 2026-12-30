#pragma once
#include <array>
#include <cmath>
#include <cstddef>
namespace veng {
template<class Scalar> struct GeometryArithmetic {
  Scalar Add(Scalar a,Scalar b) const {return a+b;}
  Scalar Sub(Scalar a,Scalar b) const {return a-b;}
  Scalar Mul(Scalar a,Scalar b) const {return a*b;}
  Scalar Div(Scalar a,Scalar b) const {return a/b;}
  Scalar Abs(Scalar a) const {return std::fabs(a);}
  Scalar Neg(Scalar a) const {return -a;}
  double WideAdd(double a,double b) const {return a+b;}
  double WideSub(double a,double b) const {return a-b;}
  double WideMul(double a,double b) const {return a*b;}
};
// Requires an ordered polygon and a normalized plane.
template<class Point> decltype(auto) GeometryCoordinate(Point& point,std::size_t axis) {
  return axis==0 ? (point.x) : axis==1 ? (point.y) : (point.z);
}
template<class Scalar> Scalar ClampBoxCoordinate(Scalar value,Scalar halfExtent) {
  const double converted=static_cast<double>(value);
  if(converted < -static_cast<double>(halfExtent)) return -halfExtent;
  if(converted > static_cast<double>(halfExtent)) return halfExtent;
  return value;
}
template<class Plane,class Point,class Math>
auto PlaneDistance(const Plane& plane,const Point& point,Math math) {
  using Scalar=decltype(point.x);

  Scalar value = math.Mul(plane.normal[0], point.x);
  value = math.Add(value, math.Mul(plane.normal[1], point.y));
  value = math.Add(value, math.Mul(plane.normal[2], point.z));
  return math.Sub(value, plane.constant);
}
template<class Point,class Scalar,class Math>
Point IntersectPlaneEdge(const Point& current,const Point& previous,
                        Scalar currentDistance,Scalar previousDistance,Math math) {
  const Scalar parameter =
      math.Div(currentDistance, math.Sub(currentDistance, previousDistance));
  return {
      math.Add(current.x, math.Mul(math.Sub(previous.x, current.x), parameter)),
      math.Add(current.y, math.Mul(math.Sub(previous.y, current.y), parameter)),
      math.Add(current.z, math.Mul(math.Sub(previous.z, current.z), parameter)),
  };
}
// Clip a convex polygon to distance >= 0 in vertex order, within fixed capacity.
template<class Scalar,class Point,std::size_t Capacity,class Distance,class Intersection>
void ClipConvexPolygon(std::array<Point,Capacity>& points,std::size_t& count,
                       Distance distance,Intersection intersect) {
  std::array<Scalar, Capacity> signedDistance{};
  std::array<bool, Capacity> inside{};
  size_t insideCount = 0;
  size_t firstInside = count;
  for (size_t index = 0; index < count; ++index) {
    const Scalar value=distance(points[index]);
    signedDistance[index] = value;
    inside[index] = value >= 0.0F;
    if (inside[index]) {
      if (firstInside == count) firstInside = index;
      ++insideCount;
    }
  }

  if (insideCount == 0u) {
    count = 0u;
    return;
  }
  if (insideCount == count) return;

  if (count == 2u) {
    const size_t outsideIndex = firstInside == 0u ? 1u : 0u;
    points[outsideIndex] = intersect(
        points[firstInside], points[outsideIndex],
        signedDistance[firstInside], signedDistance[outsideIndex]);
    return;
  }

  std::array<Point, Capacity> clipped{};
  size_t clippedCount = 0u;
  const auto append = [&](const Point& point) {
    if (clippedCount < clipped.size()) clipped[clippedCount++] = point;
  };

  if (firstInside > 0u) {
    append(intersect(
        points[firstInside], points[firstInside - 1u],
        signedDistance[firstInside], signedDistance[firstInside - 1u]));
    size_t index = firstInside;
    while (index < count && inside[index]) append(points[index++]);
    const size_t outsideIndex = index < count ? index : 0u;
    const size_t lastInside = index == 0u ? count - 1u : index - 1u;
    append(intersect(
        points[outsideIndex], points[lastInside],
        signedDistance[outsideIndex], signedDistance[lastInside]));
  } else {
    size_t index = 0u;
    while (index < count && inside[index]) append(points[index++]);
    const size_t lastInside = index - 1u;
    append(intersect(
        points[index], points[lastInside], signedDistance[index],
        signedDistance[lastInside]));
    while (index < count && !inside[index]) ++index;
    if (index < count) {
      append(intersect(
          points[index], points[index - 1u], signedDistance[index],
          signedDistance[index - 1u]));
      while (index < count) append(points[index++]);
    } else {
      append(intersect(
          points[0], points[count - 1u], signedDistance[0],
          signedDistance[count - 1u]));
    }
  }

  points = clipped;
  count = clippedCount;
}
template<class Point,class Math>
auto SquaredPointDistance(const Point& left,const Point& right,Math math) {
  using Scalar=decltype(left.x);

  const Scalar dx = math.Sub(left.x, right.x);
  const Scalar dy = math.Sub(left.y, right.y);
  const Scalar dz = math.Sub(left.z, right.z);
  Scalar value = math.Add(math.Mul(dx, dx), 0.0F);
  value = math.Add(value, math.Mul(dy, dy));
  return math.Add(value, math.Mul(dz, dz));
}
template<class Point,class Scalar,class Math>
Scalar SquaredSegmentDistance(const Point& point,const Point& origin,
    const Point& direction,Scalar& parameter,Math math) {
  Point difference{math.Sub(point.x, origin.x), math.Sub(point.y, origin.y),
                   math.Sub(point.z, origin.z)};
  Scalar dot = math.Add(math.Mul(direction.x, difference.x), 0.0F);
  dot = math.Add(dot, math.Mul(direction.y, difference.y));
  dot = math.Add(dot, math.Mul(direction.z, difference.z));
  if (!(0.0F < dot)) {
    parameter = 0.0F;
  } else {
    Scalar directionSquared = math.Add(math.Mul(direction.x, direction.x), 0.0F);
    directionSquared = math.Add(directionSquared,
                            math.Mul(direction.y, direction.y));
    directionSquared = math.Add(directionSquared,
                            math.Mul(direction.z, direction.z));
    if (dot < directionSquared) {
      parameter = math.Div(dot, directionSquared);
      difference.x =
          math.Sub(difference.x, math.Mul(direction.x, parameter));
      difference.y =
          math.Sub(difference.y, math.Mul(direction.y, parameter));
      difference.z =
          math.Sub(difference.z, math.Mul(direction.z, parameter));
    } else {
      parameter = 1.0F;
      difference.x = math.Sub(difference.x, direction.x);
      difference.y = math.Sub(difference.y, direction.y);
      difference.z = math.Sub(difference.z, direction.z);
    }
  }
  Scalar squared = math.Add(math.Mul(difference.x, difference.x), 0.0F);
  squared = math.Add(squared, math.Mul(difference.y, difference.y));
  return math.Add(squared, math.Mul(difference.z, difference.z));
}
template<class Surface,class Point,class Scalar,class Math>
Point ClosestPointOnClippedBox(const Surface& surface,const Point& query,
    Scalar sidedness,Scalar halfExtent,Scalar initialSquared,Math math) {
  const Point localQuery{
      math.Sub(query.x, surface.center.x), math.Sub(query.y, surface.center.y),
      math.Sub(query.z, surface.center.z)};
  Point closest{};
  Scalar bestFace = initialSquared;
  const Scalar planeDistance =
      PlaneDistance(surface.plane, localQuery,math);
  const Point projection{
      math.Sub(localQuery.x,
           math.Mul(surface.plane.normal[0], planeDistance)),
      math.Sub(localQuery.y,
           math.Mul(surface.plane.normal[1], planeDistance)),
      math.Sub(localQuery.z,
           math.Mul(surface.plane.normal[2], planeDistance)),
  };
  const Scalar planeSquared = math.Mul(planeDistance, planeDistance);
  if (static_cast<double>(math.Abs(projection.x)) <= static_cast<double>(halfExtent) &&
      static_cast<double>(math.Abs(projection.y)) <= static_cast<double>(halfExtent) &&
      static_cast<double>(math.Abs(projection.z)) <= static_cast<double>(halfExtent) &&
      (planeDistance < 0.0F) == (sidedness < 0.0F) &&
      bestFace > planeSquared) {
    bestFace = planeSquared;
    closest = projection;
  }

  for (size_t dimension = 0; dimension < 3u; ++dimension) {
    for (int sign = -1; sign <= 1; sign += 2) {
      Point face{ClampBoxCoordinate(localQuery.x,halfExtent),
                 ClampBoxCoordinate(localQuery.y,halfExtent),
                 ClampBoxCoordinate(localQuery.z,halfExtent)};
      GeometryCoordinate(face,dimension) = sign < 0 ? -halfExtent : halfExtent;
      const Scalar facePlaneDistance =
          PlaneDistance(surface.plane, face,math);
      if ((facePlaneDistance < 0.0F) != (math.Neg(sidedness) < 0.0F)) {
        continue;
      }
      const Scalar squared = SquaredPointDistance(face, localQuery,math);
      if (bestFace > squared) {
        bestFace = squared;
        closest = face;
      }
    }
  }

  Scalar bestPolygon = initialSquared;
  Point polygonClosest{};
  if (surface.polygonCount == 1u) {
    bestPolygon = SquaredPointDistance(surface.polygon[0], localQuery,math);
    polygonClosest = surface.polygon[0];
  } else if (surface.polygonCount > 1u) {
    for (size_t current = 0; current < surface.polygonCount; ++current) {
      const size_t previous = current == 0u
                                  ? surface.polygonCount - 1u
                                  : current - 1u;
      const Point& origin = surface.polygon[previous];
      const Point direction{
          math.Sub(surface.polygon[current].x, origin.x),
          math.Sub(surface.polygon[current].y, origin.y),
          math.Sub(surface.polygon[current].z, origin.z),
      };
      Scalar parameter = 0.0F;
      const Scalar squared = SquaredSegmentDistance(
          localQuery, origin, direction, parameter,math);
      if (bestPolygon > squared) {
        bestPolygon = squared;
        polygonClosest = {
            math.Add(math.Mul(direction.x, parameter), origin.x),
            math.Add(math.Mul(direction.y, parameter), origin.y),
            math.Add(math.Mul(direction.z, parameter), origin.z),
        };
      }
    }
  }
  if (bestFace > bestPolygon) closest = polygonClosest;
  closest.x = math.Add(closest.x, surface.center.x);
  closest.y = math.Add(closest.y, surface.center.y);
  closest.z = math.Add(closest.z, surface.center.z);
  return closest;
}
template<class Surface,class Point,class Scalar,class Math>
Scalar SquaredDistanceToClippedBox(const Surface& surface,const Point& query,
    Scalar sidedness,Scalar maximumSquared,Scalar halfExtent,Scalar initialSquared,
    Scalar rejectedDistance,double lowerBoundScale,Math math) {
  if (!surface.valid) return rejectedDistance;
  const Point relative{
      math.Sub(query.x, surface.center.x), math.Sub(query.y, surface.center.y),
      math.Sub(query.z, surface.center.z)};
  Scalar lowerSquared = 0.0F;
  for (size_t dimension = 0; dimension < 3u; ++dimension) {
    const double absolute =
        static_cast<double>(math.Abs(GeometryCoordinate(relative,dimension)));
    if (absolute > static_cast<double>(halfExtent)) {
      const Scalar outside = static_cast<Scalar>(math.WideSub(absolute, static_cast<double>(halfExtent)));
      lowerSquared = math.Add(lowerSquared, math.Mul(outside, outside));
    }
  }
  if (!(lowerSquared <= maximumSquared)) {
    return rejectedDistance;
  }

  const Point closest =
      ClosestPointOnClippedBox(surface,query,sidedness,halfExtent,initialSquared,math);
  const Scalar dx = math.Sub(query.x, closest.x);
  const Scalar dy = math.Sub(query.y, closest.y);
  const Scalar dz = math.Sub(query.z, closest.z);
  double squared = math.WideAdd(math.WideMul(static_cast<double>(dx),
                             static_cast<double>(dx)), 0.0);
  squared = math.WideAdd(squared, math.WideMul(static_cast<double>(dy),
                               static_cast<double>(dy)));
  squared = math.WideAdd(squared, math.WideMul(static_cast<double>(dz),
                               static_cast<double>(dz)));
  Scalar result = static_cast<Scalar>(squared);
  if (math.WideMul(static_cast<double>(lowerSquared), lowerBoundScale) >
      static_cast<double>(result)) {
    result = lowerSquared;
  }
  return result;
}
} // namespace veng
