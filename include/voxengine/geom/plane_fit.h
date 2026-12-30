#pragma once
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "voxengine/math/spectral.h"

namespace veng {
template<class Vector,class Arithmetic=FloatGeometryArithmetic>
bool OrthogonalPlaneFit3(size_t count, const Vector* points,
                                Vector& center, Vector& normal, Arithmetic arithmetic = {}) noexcept {
  if(!count || !points) return false;
  center = points[0];
  for (size_t index = 1; index < count; ++index) {
    center.x = arithmetic.Add(center.x, points[index].x);
    center.y = arithmetic.Add(center.y, points[index].y);
    center.z = arithmetic.Add(center.z, points[index].z);
  }
  const float inverse = arithmetic.Div(1.0F, arithmetic.FromInt(static_cast<int>(count)));
  center.x = arithmetic.Mul(center.x, inverse);
  center.y = arithmetic.Mul(center.y, inverse);
  center.z = arithmetic.Mul(center.z, inverse);

  if (count == 3u) {
    const Vector first{
        arithmetic.Sub(points[1].x, points[0].x),
        arithmetic.Sub(points[1].y, points[0].y),
        arithmetic.Sub(points[1].z, points[0].z)};
    const Vector second{
        arithmetic.Sub(points[2].x, points[0].x),
        arithmetic.Sub(points[2].y, points[0].y),
        arithmetic.Sub(points[2].z, points[0].z)};
    normal.x = arithmetic.Sub(arithmetic.Mul(first.y, second.z),
                    arithmetic.Mul(first.z, second.y));
    normal.y = arithmetic.Sub(arithmetic.Mul(first.z, second.x),
                    arithmetic.Mul(first.x, second.z));
    normal.z = arithmetic.Sub(arithmetic.Mul(first.x, second.y),
                    arithmetic.Mul(first.y, second.x));
    return true;
  }

  float xx = 0.0F;
  float xy = 0.0F;
  float xz = 0.0F;
  float yy = 0.0F;
  float yz = 0.0F;
  float zz = 0.0F;
  for (size_t index = 0; index < count; ++index) {
    const float y = arithmetic.Sub(points[index].y, center.y);
    const float x = arithmetic.Sub(points[index].x, center.x);
    const float z = arithmetic.Sub(points[index].z, center.z);
    xx = arithmetic.Add(xx, arithmetic.Mul(x, x));
    xy = arithmetic.Add(xy, arithmetic.Mul(x, y));
    xz = arithmetic.Add(xz, arithmetic.Mul(x, z));
    yy = arithmetic.Add(yy, arithmetic.Mul(y, y));
    yz = arithmetic.Add(yz, arithmetic.Mul(y, z));
    zz = arithmetic.Add(zz, arithmetic.Mul(z, z));
  }
  float scatter[3][3] = {
      {xx, xy, xz},
      {xy, yy, yz},
      {xz, yz, zz},
  };
  normal = SmallestEigenvector3<Vector>(scatter,arithmetic);
  return true;
}

}  // namespace veng
