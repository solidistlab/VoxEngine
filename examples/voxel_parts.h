#pragma once

#include <voxengine/field/adapt/sparse_grid.h>

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace parts {
using Labels = veng::SparseGrid3<uint8_t>;
using Point = veng::Coord3d;

// Rasterize each part in its own bounding box. Later parts paint over earlier ones.
class Layer {
 public:
  Labels grid{0, .5};

  template <class Inside>
  void Stamp(Point lo, Point hi, uint8_t color, Inside inside) {
    const auto h = grid.Spacing();
    veng::Coord3i start{}, end{};
    for (int a = 0; a < 3; ++a) {
      start[a] = int(std::ceil(lo[a] / h));
      end[a] = int(std::floor(hi[a] / h));
    }
    for (int x = start[0]; x <= end[0]; ++x)
      for (int y = start[1]; y <= end[1]; ++y)
        for (int z = start[2]; z <= end[2]; ++z)
          if (inside(x * h, y * h, z * h)) grid.Set({x, y, z}, color);
  }

  // Interpolate two horizontal profiles with clipped corners.
  struct Section {
    double z, x, y, width, depth;
  };
  void Loft(uint8_t color, Section a, Section b, double bevel = 0) {
    Stamp({std::min(a.x - a.width / 2, b.x - b.width / 2),
           std::min(a.y - a.depth / 2, b.y - b.depth / 2), a.z},
          {std::max(a.x + a.width / 2, b.x + b.width / 2),
           std::max(a.y + a.depth / 2, b.y + b.depth / 2), b.z},
          color, [&](double x, double y, double z) {
            const double t = (z - a.z) / (b.z - a.z);
            const auto mix = [t](double l, double r) { return l + (r - l) * t; };
            const double dx = mix(a.width, b.width) / 2 - std::abs(x - mix(a.x, b.x));
            const double dy = mix(a.depth, b.depth) / 2 - std::abs(y - mix(a.y, b.y));
            return dx >= 0 && dy >= 0 && dx + dy >= bevel;
          });
  }

  void Box(uint8_t color, double x, double y, double z, double w, double d, double h,
           double bevel = 0) {
    Loft(color, {z - h / 2, x, y, w, d}, {z + h / 2, x, y, w, d}, bevel);
  }

  void Ellipsoid(uint8_t color, Point c, Point r) {
    Stamp({c[0] - r[0], c[1] - r[1], c[2] - r[2]}, {c[0] + r[0], c[1] + r[1], c[2] + r[2]}, color,
          [&](double x, double y, double z) {
            const auto sq = [](double v) { return v * v; };
            return sq((x - c[0]) / r[0]) + sq((y - c[1]) / r[1]) + sq((z - c[2]) / r[2]) <= 1;
          });
  }

  void Cylinder(uint8_t color, Point a, Point b, double radius) {
    Point lo{}, hi{}, axis{};
    double length2 = 0;
    for (int i = 0; i < 3; ++i) {
      lo[i] = std::min(a[i], b[i]) - radius;
      hi[i] = std::max(a[i], b[i]) + radius;
      axis[i] = b[i] - a[i];
      length2 += axis[i] * axis[i];
    }
    Stamp(lo, hi, color, [&](double x, double y, double z) {
      x -= a[0];
      y -= a[1];
      z -= a[2];
      const double dot = x * axis[0] + y * axis[1] + z * axis[2];
      return dot >= 0 && dot <= length2 &&
             x * x + y * y + z * z - dot * dot / length2 <= radius * radius;
    });
  }
};
}  // namespace parts
