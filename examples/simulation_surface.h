#pragma once
#include "simulation.h"
#include <voxengine/field/adapt/sparse_grid.h>
#include <voxengine/field/ops/mesh.h>

namespace lab {
// Convert only for display. Physical state stays double throughout the solve.
template <class Paint>
void Surface(const Grid& g, const Field& values, double iso, double outside, Paint paint) {
  veng::SparseGrid3<double> grid(outside);
  for (int i = 0; i < g.count; ++i)
    if (values[i] < outside) grid.Set(g.Point(i), values[i]);
  const auto mesh = veng::ExtractSurface(grid, iso);
  glBegin(GL_TRIANGLES);
  for (auto f : mesh.faces) {
    const auto a = mesh.vertices[f[0]], b = mesh.vertices[f[1]], c = mesh.vertices[f[2]];
    const auto normal =
        veng::mesh_detail::Cross(veng::mesh_detail::Sub(b, a), veng::mesh_detail::Sub(c, a));
    const double d = std::sqrt(veng::mesh_detail::Dot(normal, normal));
    if (d < 1e-15) continue;
    const double sun = veng::mesh_detail::Dot(normal, {-.43, -.48, .765}) / d;
    const double rim = veng::mesh_detail::Dot(normal, {.82, .4, .4}) / d;
    const double light =
        .51 + .58 * std::max(0., sun) + .26 * std::max(0., rim) + .12 * normal[2] / d;
    for (auto p : {a, b, c}) {
      const int i =
          g.Index(std::clamp(int(p[0] + .5), 0, g.nx - 1), std::clamp(int(p[1] + .5), 0, g.ny - 1),
                  std::clamp(int(p[2] + .5), 0, g.nz - 1));
      Color(paint(i, p), light);
      Vertex(p);
    }
  }
  glEnd();
}
}  // namespace lab
