#pragma once

#include <array>
#include <charconv>
#include <cmath>
#include <sstream>
#include <string>
#include <cstdint>
#include <stdexcept>
#include <vector>

#include "voxengine/field/adapt/sparse_grid.h"
#include "voxengine/field/adapt/volume_topology.h"
#include "voxengine/field/ops/sparse.h"
#include "voxengine/geom/triangle_mesh.h"

namespace veng::renderer::detail {
using Point = veng::Coord3d;

struct Vertex {
  Point position, normal;
};
using Batch = std::vector<Vertex>;

inline void ToWorld(Batch& vertices, const Affine3& transform) {
  for (auto& v : vertices) {
    v.position = transform.Apply(v.position);
    v.normal = transform.Normal(v.normal);
  }
}

inline Batch Surface(const veng::TriangleMesh3& mesh) {
  if (mesh.faces.empty()) throw std::invalid_argument("Expected a nonempty surface");
  for (const auto& point : mesh.vertices)
    for (double x : point)
      if (!std::isfinite(x)) throw std::invalid_argument("Non-finite vertex");
  std::vector<Point> normals(mesh.vertices.size());
  for (const auto& f : mesh.faces) {
    const auto& a = mesh.vertices.at(f[0]);
    const auto& b = mesh.vertices.at(f[1]);
    const auto& c = mesh.vertices.at(f[2]);
    for (int i = 0; i < 3; ++i) {
      const int j = (i + 1) % 3, k = (i + 2) % 3;
      const double area = (b[j] - a[j]) * (c[k] - a[k]) - (b[k] - a[k]) * (c[j] - a[j]);
      for (auto index : f) normals[index][i] += area;
    }
  }
  Batch result;
  result.reserve(3 * mesh.faces.size());
  for (const auto& f : mesh.faces)
    for (auto index : f) result.push_back({mesh.vertices[index], normals[index]});
  return result;
}

// Adjacent solid cells hide their shared face, even across different labels.
template <class Grid, class Solid, class Shade>
Batch ExposedFaces(const Grid& field, Solid solid, Shade shade) {
  Batch result;
  field.ForEachActive([&](veng::Coord3i p, auto value) {
    if (!solid(value)) return;
    for (int axis = 0; axis < 3; ++axis) {
      for (int sign : {-1, 1}) {
        auto neighbor = p;
        if (p[axis] != (sign > 0 ? INT32_MAX : INT32_MIN)) {
          neighbor[axis] += sign;
          if (solid(field.Sample(neighbor))) continue;
        }
        Point normal{};
        normal[axis] = sign;
        for (int corner : {0, 1, 3, 2}) {
          Coord3i offset{};
          offset[axis] = sign;
          offset[(axis + 1) % 3] = (corner & 1) ? sign : -sign;
          offset[(axis + 2) % 3] = (corner & 2) ? 1 : -1;
          Point v{};
          for (int i = 0; i < 3; ++i) v[i] = (p[i] + 0.5 * offset[i]) * field.Spacing();
          result.push_back({v, normal});
          shade(value, p, axis, offset);
        }
      }
    }
  });
  return result;
}

inline Batch Voxels(const SparseGrid3<float>& field) {
  if (!(field.OutsideValue() > 0)) throw std::invalid_argument("Expected a positive exterior");
  return ExposedFaces(field, [](float value) { return value < 0; }, [](auto...) {});
}

using Color = std::array<uint8_t, 3>;
using Colors = std::vector<Color>;

inline Colors ParsePalette(const std::string& text) {
  std::istringstream input(text);
  Colors palette(1);
  for (std::string rgb; input >> rgb;) {
    uint32_t value = 0;
    const auto end = rgb.data() + rgb.size();
    const auto parsed = std::from_chars(rgb.data(), end, value, 16);
    if (rgb.size() != 6 || parsed.ec != std::errc{} || parsed.ptr != end || palette.size() >= 256)
      throw std::invalid_argument("Expected up to 255 RRGGBB colors");
    palette.push_back({uint8_t(value >> 16), uint8_t(value >> 8), uint8_t(value)});
  }
  if (palette.size() == 1) throw std::invalid_argument("Empty palette");
  return palette;
}

// Occlusion at a corner depends on the two side cells and the diagonal outside its face.
inline Batch LabelFaces(const SparseGrid3<uint8_t>& field, const Colors& palette, Colors& colors) {
  if (field.OutsideValue() != 0) throw std::invalid_argument("Label zero must be empty");
  colors.clear();
  const auto solid = [&](uint8_t label) {
    if (label >= palette.size()) throw std::invalid_argument("Missing label color");
    return label != 0;
  };
  auto geometry = ExposedFaces(field, solid, [&](uint8_t label, Coord3i p, int axis, Coord3i offset) {
    const auto blocked = [&](int skip) {
      auto q = p;
      for (int i = 0; i < 3; ++i) {
        if (i == skip) continue;
        if (q[i] == (offset[i] > 0 ? INT32_MAX : INT32_MIN)) return false;
        q[i] += offset[i];
      }
      return field.Sample(q) != 0;
    };
    const int sides = blocked((axis + 1) % 3) + blocked((axis + 2) % 3);
    const int occlusion = sides == 2 ? 3 : sides + blocked(-1);
    Color color = palette[label];
    for (auto& c : color) c = uint8_t(c * (100 - 16 * occlusion) / 100);
    colors.push_back(color);
  });
  if (geometry.empty()) throw std::invalid_argument("Empty label field");
  return geometry;
}

// Classification is by occupied cell, independent of the distance band.
using Labels = SparseGrid3<uint8_t>;

inline Labels Occupancy(const SparseGrid3<float>& grid) {
  if (!(grid.OutsideValue() > 0)) throw std::invalid_argument("Expected a positive exterior");
  return MapSparse<Labels>(grid, [](float v) { return uint8_t(v < 0); });
}

inline Labels Changes(const Labels& before, const Labels& after) {
  if (before.OutsideValue() || after.OutsideValue())
    throw std::invalid_argument("Label zero must be empty");
  return CombineSparse(before, after, [](uint8_t a, uint8_t b) -> uint8_t {
    if (a == b) return 0;
    if (!b) return 1;  // Removed
    if (!a) return 2;  // Added
    return 3;          // Relabeled
  });
}

}  // namespace veng::renderer::detail
