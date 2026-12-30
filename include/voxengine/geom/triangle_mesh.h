#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <stdexcept>
#include <utility>
#include <vector>

#include "voxengine/core/coord_types.h"

namespace veng {

struct TriangleMesh3 {
  std::vector<Coord3d> vertices;
  std::vector<std::array<uint32_t, 3>> faces;
};

namespace mesh_detail {
inline Coord3d Sub(Coord3d a, Coord3d b) {
  return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}
inline double Dot(Coord3d a, Coord3d b) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
inline Coord3d Cross(Coord3d a, Coord3d b) {
  return {a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0]};
}
inline double SegmentSquared(Coord3d p, Coord3d a, Coord3d b) {
  const auto e = Sub(b, a);
  const auto v = Sub(p, a);
  const double t = std::clamp(Dot(v, e) / Dot(e, e), 0.0, 1.0);
  const auto d = Sub(v, {t*e[0], t*e[1], t*e[2]});
  return Dot(d, d);
}
inline double TriangleDistance(Coord3d p, Coord3d a, Coord3d b, Coord3d c) {
  const auto normal = Cross(Sub(b, a), Sub(c, a));
  const auto outside = [&](Coord3d x, Coord3d y) {
    return Dot(Cross(Sub(y, x), Sub(p, x)), normal) < 0;
  };
  if (outside(a,b) || outside(b,c) || outside(c,a))
    return std::sqrt((std::min)({SegmentSquared(p,a,b), SegmentSquared(p,b,c),
                                  SegmentSquared(p,c,a)}));
  return std::abs(Dot(Sub(p,a), normal)) / std::sqrt(Dot(normal, normal));
}
}  // namespace mesh_detail

// Check the indexed surface before parity filling. Self-intersections are caller-owned.
inline void CheckClosedMesh(const TriangleMesh3& mesh) {
  using namespace mesh_detail;
  std::map<std::pair<uint32_t, uint32_t>, unsigned> edges;
  for (const auto& v : mesh.vertices)
    for (double value : v)
      if (!std::isfinite(value)) throw std::invalid_argument("nonfinite mesh vertex");
  for (const auto& f : mesh.faces) {
    for (auto i : f)
      if (i >= mesh.vertices.size()) throw std::out_of_range("mesh vertex index");
    const auto& a = mesh.vertices[f[0]];
    const auto n = Cross(Sub(mesh.vertices[f[1]], a), Sub(mesh.vertices[f[2]], a));
    if (!(Dot(n, n) > 0) || !std::isfinite(Dot(n, n)))
      throw std::invalid_argument("degenerate triangle");
    for (int i = 0; i < 3; ++i) {
      const auto key = std::minmax(f[i], f[(i + 1) % 3]);
      if (++edges[key] > 2) throw std::invalid_argument("nonmanifold mesh edge");
    }
  }
  for (const auto& entry : edges)
    if (entry.second != 2) throw std::invalid_argument("open mesh edge");
}

}  // namespace veng
