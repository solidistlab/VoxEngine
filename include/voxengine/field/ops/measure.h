#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>

#include "voxengine/core/coord_types.h"

namespace veng {

struct VoxelMeasures3 {
  std::size_t cells=0;
  double volume=0;
  double area=0;
  Coord3d centroid{};
  std::array<Coord3d,3> inertia{};
};

// Unit density cubes centered at lattice samples. Inertia about the centroid.
template<class Grid, class Occupied>
VoxelMeasures3 MeasureVoxels3(const Grid& field, Occupied occupied) {
  if (occupied(field.OutsideValue())) throw std::invalid_argument("unbounded solid");
  VoxelMeasures3 m;
  const double h=field.Spacing();
  const double mass=h*h*h;
  std::array<Coord3d,3> covariance{};
  std::size_t faces=0;
  field.ForEachActive([&](Coord3i p, auto value) {
    if (!occupied(value)) return;
    ++m.cells;
    Coord3d delta{};
    for (int d=0;d<3;++d) {
      delta[d]=p[d]*h-m.centroid[d];
      m.centroid[d]+=delta[d]/double(m.cells);
      for (int side : {-1,1}) {
        auto q=p;
        if (q[d]==(side<0 ? (std::numeric_limits<int32_t>::min)()
                           : (std::numeric_limits<int32_t>::max)())) {++faces; continue;}
        q[d]+=side;
        faces+=!occupied(field.Sample(q));
      }
    }
    for (int i=0;i<3;++i)
      for (int j=0;j<3;++j)
        covariance[i][j]+=delta[i]*delta[j]*(double(m.cells-1)/double(m.cells));
  });
  m.volume=mass*double(m.cells);
  m.area=h*h*double(faces);
  for (int i=0;i<3;++i)
    for (int j=0;j<3;++j)
      m.inertia[i][j]=i==j ? mass*(covariance[(i+1)%3][(i+1)%3]+
          covariance[(i+2)%3][(i+2)%3])+m.volume*h*h/6 : -mass*covariance[i][j];
  return m;
}

}  // namespace veng
