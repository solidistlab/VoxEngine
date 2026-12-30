#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <stdexcept>


namespace veng {
// Keep corner, edge and triangle order fixed for reproducible ties.
template <class Masks, class Rows, class Inside, class EdgeOffset>
int TriangulateCube(const std::array<float, 8>& corners,
                    std::array<float, 45>& triangles, const Masks& edgeMasks,
                    const Rows& rows, Inside inside, EdgeOffset edgeOffset) {
  uint32_t flag = 0;
  for (uint32_t corner = 0; corner < 8; ++corner)
    if (inside(corners[corner])) flag |= 1u << corner;
  const int32_t edgeMask = edgeMasks[flag];
  int count = 0;
  triangles.fill(0.0f);
  if (edgeMask == 0) return 0;

  std::array<std::array<float, 3>, 12> edge{};
  auto set = [&](int index, float x, float y, float z) {
    edge[index] = {x, y, z};
  };
  float t = 0.0f;
  if (edgeMask & 0x001) {
    t = edgeOffset(corners[0], corners[1]);
    set(0, t + 0.0f, t * 0.0f + 0.0f, t * 0.0f + 0.0f);
  }
  if (edgeMask & 0x002) {
    t = edgeOffset(corners[1], corners[2]);
    set(1, 0.0f * t + 1.0f, t + 0.0f, 0.0f * t + 0.0f);
  }
  if (edgeMask & 0x004) {
    t = edgeOffset(corners[2], corners[3]);
    set(2, 1.0f - t, t * 0.0f + 1.0f, t * 0.0f + 0.0f);
  }
  if (edgeMask & 0x008) {
    t = edgeOffset(corners[3], corners[0]);
    set(3, 0.0f * t + 0.0f, 1.0f - t, 0.0f * t + 0.0f);
  }
  if (edgeMask & 0x010) {
    t = edgeOffset(corners[4], corners[5]);
    set(4, t + 0.0f, t * 0.0f + 0.0f, t * 0.0f + 1.0f);
  }
  if (edgeMask & 0x020) {
    t = edgeOffset(corners[5], corners[6]);
    set(5, 0.0f * t + 1.0f, t + 0.0f, 0.0f * t + 1.0f);
  }
  if (edgeMask & 0x040) {
    t = edgeOffset(corners[6], corners[7]);
    set(6, 1.0f - t, t * 0.0f + 1.0f, t * 0.0f + 1.0f);
  }
  if (edgeMask & 0x080) {
    t = edgeOffset(corners[7], corners[4]);
    set(7, 0.0f * t + 0.0f, 1.0f - t, 0.0f * t + 1.0f);
  }
  if (edgeMask & 0x100) {
    t = edgeOffset(corners[0], corners[4]);
    set(8, 0.0f * t + 0.0f, 0.0f * t + 0.0f, t + 0.0f);
  }
  if (edgeMask & 0x200) {
    t = edgeOffset(corners[1], corners[5]);
    set(9, 0.0f * t + 1.0f, 0.0f * t + 0.0f, t + 0.0f);
  }
  if (edgeMask & 0x400) {
    t = edgeOffset(corners[2], corners[6]);
    set(10, 0.0f * t + 1.0f, 0.0f * t + 1.0f, t + 0.0f);
  }
  if (edgeMask & 0x800) {
    t = edgeOffset(corners[3], corners[7]);
    set(11, 0.0f * t + 0.0f, 0.0f * t + 1.0f, t + 0.0f);
  }

  const auto& row = rows[flag];
  for (int triangle = 0; triangle < 5 && row[3 * triangle] >= 0; ++triangle) {
    for (int vertex = 0; vertex < 3; ++vertex) {
      const auto& point = edge[static_cast<size_t>(row[3 * triangle + vertex])];
      for (int coordinate = 0; coordinate < 3; ++coordinate)
        triangles[9 * triangle + 3 * vertex + coordinate] = point[coordinate];
    }
    ++count;
  }
  return count;
}

// Mean oriented area vector, before any normalization or fallback.
struct TriangleAreaMean {
  std::array<float, 3> mean{};
  std::array<float, 3> first{};
};

inline TriangleAreaMean MeanTriangleAreaVector(
    const std::array<float, 45>& triangles, int count) {
  if (count < 0 || count > 5) throw std::out_of_range("cube triangle count");
  TriangleAreaMean result;
  for (int i = 0; i < count; ++i) {
    const auto* first = triangles.data() + 9 * i;
    const auto* second = first + 3;
    const auto* third = first + 6;
    const std::array<float, 3> ab{{second[0] - first[0],
                                  second[1] - first[1],
                                  second[2] - first[2]}};
    const std::array<float, 3> ac{{third[0] - first[0],
                                  third[1] - first[1],
                                  third[2] - first[2]}};
    const std::array<float, 3> area{{
        0.5f * (ab[1] * ac[2] - ab[2] * ac[1]),
        0.5f * (ab[2] * ac[0] - ab[0] * ac[2]),
        0.5f * (ab[0] * ac[1] - ab[1] * ac[0])}};
    if (i == 0) result.first = area;
    for (int axis = 0; axis < 3; ++axis) result.mean[axis] += area[axis];
  }
  if (count > 1)
    for (float& v : result.mean) v /= static_cast<float>(count);
  return result;
}

}  // namespace veng
