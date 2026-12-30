#pragma once
#include <cmath>
#include <cstdint>

namespace veng {
// Supply at least two points. Counts other than 0 and 4 use the triangle path.
template <class Normalize, class Orient, class Emit>
bool FitTriangleOrQuad(const float* points, uint32_t numPoints, int threshold,
                       Normalize normalize, Orient orient, Emit emit) {
  if (numPoints == 0) {
    return false;
  }

  const float* p0 = &points[0];
  const float* p1 = &points[3];

  const float* p2 = numPoints >= 3 ? &points[6] : p1;
  const float* p3 = numPoints >= 4 ? &points[9] : p2;

  if (numPoints == 4) {
    float t0x = p1[0] - p0[0];
    float t0y = p1[1] - p0[1];
    float t0z = p1[2] - p0[2];
    float t1x = p2[0] - p0[0];
    float t1y = p2[1] - p0[1];
    float t1z = p2[2] - p0[2];

    float n0x = t0y * t1z - t0z * t1y;
    float n0y = t0z * t1x - t0x * t1z;
    float n0z = t0x * t1y - t0y * t1x;
    float mag0_sq = n0x * n0x + n0y * n0y + n0z * n0z;

    float u1x = p3[0] - p2[0];
    float u1y = p3[1] - p2[1];
    float u1z = p3[2] - p2[2];
    float u2x = p0[0] - p2[0];
    float u2y = p0[1] - p2[1];
    float u2z = p0[2] - p2[2];

    float n1x = u1y * u2z - u1z * u2y;
    float n1y = u1z * u2x - u1x * u2z;
    float n1z = u1x * u2y - u1y * u2x;
    float mag1_sq = n1x * n1x + n1y * n1y + n1z * n1z;

    float thr = static_cast<float>(threshold);
    if (mag0_sq < thr && mag1_sq < thr) {
      return false;
    }

    float qx =
        (p3[1] - p0[1]) * (p2[2] - p1[2]) - (p3[2] - p0[2]) * (p2[1] - p1[1]);
    float qy =
        (p3[2] - p0[2]) * (p2[0] - p1[0]) - (p3[0] - p0[0]) * (p2[2] - p1[2]);
    float qz =
        (p3[0] - p0[0]) * (p2[1] - p1[1]) - (p3[1] - p0[1]) * (p2[0] - p1[0]);

    normalize(qx, qy, qz);
    orient(qx, qy, qz);
    float cx = (p0[0] + p1[0] + p2[0] + p3[0]) * 0.25f;
    float cy = (p0[1] + p1[1] + p2[1] + p3[1]) * 0.25f;
    float cz = (p0[2] + p1[2] + p2[2] + p3[2]) * 0.25f;

    emit(qx, qy, qz, cx, cy, cz);
    return true;
  }

  float dx = p1[0] - p0[0];
  float dy = p1[1] - p0[1];
  float dz = p1[2] - p0[2];
  float ex = p2[0] - p0[0];
  float ey = p2[1] - p0[1];
  float ez = p2[2] - p0[2];

  float nx = dy * ez - dz * ey;
  float ny = dz * ex - dx * ez;
  float nz = dx * ey - dy * ex;
  float mag_sq = nx * nx + ny * ny + nz * nz;

  if (mag_sq < static_cast<float>(threshold)) {
    return false;
  }

  normalize(nx, ny, nz);
  orient(nx, ny, nz);
  float cx = (p0[0] + p1[0] + p2[0]) * (1.0f / 3.0f);
  float cy = (p0[1] + p1[1] + p2[1]) * (1.0f / 3.0f);
  float cz = (p0[2] + p1[2] + p2[2]) * (1.0f / 3.0f);

  emit(nx, ny, nz, cx, cy, cz);
  return true;
}
}  // namespace veng
