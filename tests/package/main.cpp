#include <voxengine/field/adapt/sparse_grid.h>
#include <voxengine/field/ops/mesh.h>
#include <voxengine/field/ops/sparse.h>

#include <iostream>

int main() {
  using Grid = veng::SparseGrid3<float>;
  auto body = veng::SphereSdf<Grid>({0, 0, 0}, 12, 1, 4);
  auto tool = veng::SphereSdf<Grid>({9, 0, 0}, 6, 1, 4);
  auto cut = veng::BooleanSdf(body, tool, veng::SparseBoolean::Difference);
  auto mesh = veng::ExtractSurface(cut);
  std::cout << mesh.faces.size() << " triangles\n";
  return mesh.faces.empty() || cut.Sample({0, 0, 0}) >= 0 || cut.Sample({9, 0, 0}) <= 0;
}
