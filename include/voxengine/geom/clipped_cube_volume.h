#pragma once
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

namespace veng {
struct CubeClipPoint {
  float x = 0.0F;
  float y = 0.0F;
  float z = 0.0F;
};

inline constexpr std::array<CubeClipPoint, 8> kCutCubeVertices = {{
    {+0.5F, +0.5F, +0.5F},
    {-0.5F, +0.5F, +0.5F},
    {-0.5F, -0.5F, +0.5F},
    {+0.5F, -0.5F, +0.5F},
    {+0.5F, +0.5F, -0.5F},
    {-0.5F, +0.5F, -0.5F},
    {-0.5F, -0.5F, -0.5F},
    {+0.5F, -0.5F, -0.5F},
}};

inline constexpr std::array<std::array<uint8_t, 4>, 6> kCutCubeFaces = {{
    {{0, 1, 2, 3}},
    {{4, 0, 3, 7}},
    {{5, 4, 7, 6}},
    {{1, 5, 6, 2}},
    {{4, 5, 1, 0}},
    {{7, 3, 2, 6}},
}};

template <class Math>
CubeClipPoint SubPoint(const CubeClipPoint& left, const CubeClipPoint& right,
                       Math math) noexcept {
  return {math.Sub(left.x, right.x), math.Sub(left.y, right.y),
          math.Sub(left.z, right.z)};
}

template <class Math>
CubeClipPoint CutCubeIntersection(uint8_t first, uint8_t second,
                                  const std::array<float, 8>& distance,
                                  Math math) {
  const uint8_t low = std::min(first, second);
  const uint8_t high = std::max(first, second);
  const float denominator = math.Sub(distance[high], distance[low]);
  const float parameter = math.Abs(math.Div(distance[low], denominator));
  const CubeClipPoint& lowPoint = kCutCubeVertices[low];
  const CubeClipPoint& highPoint = kCutCubeVertices[high];
  return {
      math.Add(lowPoint.x,
               math.Mul(math.Sub(highPoint.x, lowPoint.x), parameter)),
      math.Add(lowPoint.y,
               math.Mul(math.Sub(highPoint.y, lowPoint.y), parameter)),
      math.Add(lowPoint.z,
               math.Mul(math.Sub(highPoint.z, lowPoint.z), parameter)),
  };
}

template <class Math>
float CutCubeTriangleVolume(const CubeClipPoint& origin,
                            const CubeClipPoint& previous,
                            const CubeClipPoint& current, Math math) noexcept {
  const CubeClipPoint p = SubPoint(previous, origin, math);
  const CubeClipPoint q = SubPoint(current, origin, math);
  float tx = math.Sub(math.Mul(p.y, q.z), math.Mul(p.z, q.y));
  tx = math.Mul(tx, origin.x);
  float ty = math.Sub(math.Mul(p.z, q.x), math.Mul(q.z, p.x));
  ty = math.Mul(ty, origin.y);
  float tz = math.Sub(math.Mul(q.y, p.x), math.Mul(p.y, q.x));
  tz = math.Mul(tz, origin.z);
  return math.Mul(math.Add(math.Add(tx, ty), tz), 0x1.555556p-3f);
}

inline bool CutCubeLexLess(const CubeClipPoint& left,
                           const CubeClipPoint& right) noexcept {
  if (left.x < right.x) return true;
  if (right.x < left.x) return false;
  if (left.y < right.y) return true;
  if (right.y < left.y) return false;
  return left.z < right.z;
}

inline bool CutCubeEqual(const CubeClipPoint& left,
                         const CubeClipPoint& right) noexcept {
  return left.x == right.x && left.y == right.y && left.z == right.z;
}

template <class Math>
bool CutCubeAngularLess(const CubeClipPoint& left, const CubeClipPoint& right,
                        const CubeClipPoint& origin, float a, float b, float c,
                        Math math) noexcept {
  const CubeClipPoint u = SubPoint(left, origin, math);
  const CubeClipPoint v = SubPoint(right, origin, math);
  const float cx = math.Sub(math.Mul(u.y, v.z), math.Mul(u.z, v.y));
  const float cy = math.Sub(math.Mul(u.z, v.x), math.Mul(u.x, v.z));
  const float cz = math.Sub(math.Mul(u.x, v.y), math.Mul(u.y, v.x));
  const float dot =
      math.Add(math.Add(math.Mul(cx, a), math.Mul(cy, b)), math.Mul(cz, c));
  return dot < 0.0F;
}

template <class Math, class Result, class Overflow>
auto ClipCenteredCubeVolume(float a, float b, float c, float d, float epsilon,
                            bool shortcut, Math math, Result result,
                            Overflow overflow) {
  std::array<float, 8> distance{};
  uint32_t negative = 0;
  uint32_t positive = 0;
  const float negativeEpsilon = math.Neg(epsilon);
  for (size_t vertex = 0; vertex < distance.size(); ++vertex) {
    const CubeClipPoint& point = kCutCubeVertices[vertex];
    float value = math.Mul(point.x, a);
    value = math.Add(value, math.Mul(point.y, b));
    value = math.Add(value, math.Mul(point.z, c));
    value = math.Add(value, d);
    distance[vertex] = value;
    negative += value < negativeEpsilon;
    positive += epsilon < value;
  }

  if (negative == 8u) return result.Empty();
  if (positive == 8u) return result.Full();
  if (shortcut && math.Abs(distance[6]) > epsilon) {
    if (negative == 0u) return result.Full();
    if (positive == 0u) return result.Empty();
  }

  std::array<CubeClipPoint, 24> candidates{};
  size_t candidateCount = 0;
  float faceSum = 0.0f;
  constexpr std::array<uint8_t, 4> kEdgeFirst = {{3, 0, 1, 2}};
  constexpr std::array<uint8_t, 4> kEdgeSecond = {{0, 1, 2, 3}};
  for (const auto& face : kCutCubeFaces) {
    std::array<CubeClipPoint, 8> polygon{};
    size_t polygonCount = 0;
    for (size_t edge = 0; edge < 4; ++edge) {
      const uint8_t first = face[kEdgeFirst[edge]];
      const uint8_t second = face[kEdgeSecond[edge]];
      if (distance[first] >= 0.0F) {
        polygon[polygonCount++] = kCutCubeVertices[first];
        if (distance[first] == 0.0F) {
          if (candidateCount >= candidates.size()) overflow();
          candidates[candidateCount++] = kCutCubeVertices[first];
        }
      }
      const float product = math.Mul(distance[first], distance[second]);
      if (product < 0.0F) {
        const CubeClipPoint intersection =
            CutCubeIntersection(first, second, distance, math);
        polygon[polygonCount++] = intersection;
        if (candidateCount >= candidates.size()) overflow();
        candidates[candidateCount++] = intersection;
      }
    }
    for (size_t point = 2; point < polygonCount; ++point) {
      faceSum = math.Add(faceSum,
                         CutCubeTriangleVolume(polygon[0], polygon[point - 1],
                                               polygon[point], math));
    }
  }

  for (size_t index = 1; index < candidateCount; ++index) {
    const CubeClipPoint value = candidates[index];
    size_t destination = index;
    while (destination > 0 &&
           CutCubeLexLess(value, candidates[destination - 1])) {
      candidates[destination] = candidates[destination - 1];
      --destination;
    }
    candidates[destination] = value;
  }
  size_t uniqueCount = 0;
  for (size_t index = 0; index < candidateCount; ++index) {
    if (uniqueCount == 0 ||
        !CutCubeEqual(candidates[index], candidates[uniqueCount - 1])) {
      candidates[uniqueCount++] = candidates[index];
    }
  }

  float capSum = 0.0f;
  if (uniqueCount >= 3) {
    const CubeClipPoint origin = candidates[0];
    for (size_t index = 2; index < uniqueCount; ++index) {
      const CubeClipPoint value = candidates[index];
      size_t destination = index;
      while (destination > 1 &&
             CutCubeAngularLess(value, candidates[destination - 1], origin, a,
                                b, c, math)) {
        candidates[destination] = candidates[destination - 1];
        --destination;
      }
      candidates[destination] = value;
    }
    for (size_t point = 2; point < uniqueCount; ++point) {
      capSum =
          math.Add(capSum, CutCubeTriangleVolume(origin, candidates[point - 1],
                                                 candidates[point], math));
    }
  }

  const float sum = math.Add(faceSum, capSum);
  if (sum < 0.0F) return result.Value(0.0f);

  return result.Value(1.0F < sum ? 1.0F : sum);
}

}  // namespace veng
