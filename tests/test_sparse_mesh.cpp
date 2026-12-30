#include "sparse_check.hpp"
#include "voxengine/field/ops/mesh.h"

int main() {
  using namespace veng;
  TriangleMesh3 box{{{-2,-2,-2},{2,-2,-2},{2,2,-2},{-2,2,-2},
                      {-2,-2,2},{2,-2,2},{2,2,2},{-2,2,2}},
                    {{0,2,1},{0,3,2},{4,5,6},{4,6,7},{0,1,5},{0,5,4},
                     {1,2,6},{1,6,5},{2,3,7},{2,7,6},{3,0,4},{3,4,7}}};
  const auto solid = MeshToSdf<Grid>(box, 0.5, 1.5);
  Check(solid.Sample({0,0,0}) == -1.5f && solid.Sample({-3,0,0}) == -0.5f, "sign and band");
  Check(solid.Sample({4,0,0}) == 0 && solid.Sample({0,0,5}) == 0.5f, "mesh distance");
  CheckClosedMesh(ExtractSurface(solid));
  Reject<std::length_error>([&]{MeshToSdf<Grid>(box,0.5,1.5,1);});
  box.faces.pop_back();
  Reject<std::invalid_argument>([&]{MeshToSdf<Grid>(box,1,1);});
  const auto sphere = SphereSdf<Grid>({0,0,0}, 4.25, 1, 3);
  const auto mesh = ExtractSurface(sphere);
  CheckClosedMesh(mesh);
  Check(mesh.faces.size() > 100, "missing surface");
  for (auto f : mesh.faces) {
    using namespace mesh_detail;
    const auto& a = mesh.vertices[f[0]];
    Check(Dot(a, Cross(Sub(mesh.vertices[f[1]],a), Sub(mesh.vertices[f[2]],a))) > 0,
          "inverted normal");
  }
  const auto roundtrip = MeshToSdf<Grid>(mesh, 1, 1.5);
  Check(roundtrip.Sample({0,0,0}) < 0 && std::abs(roundtrip.Sample({4,0,0}) + 0.25) < 0.04,
        "surface round trip");
  Check(ExtractSurface(Grid(2)).faces.empty(), "empty surface");
  const auto translated = ExtractSurface(SphereSdf<Grid>({-17,9,8}, 5, 1, 2));
  CheckClosedMesh(translated);
  const auto back = MeshToSdf<Grid>(translated, 1, 1.5);
  Check(back.Sample({-17,9,8}) < 0 && back.Sample({-20,13,8}) == 0, "on-grid sphere");
  using Occupancy = SparseGrid3<uint8_t>;
  const auto mask = MapSparse<Occupancy>(solid, [](float phi) -> uint8_t {return phi < 0;});
  const auto projected = MapSparse<Grid>(mask, [](uint8_t v) {return v ? -0.5f : 0.5f;});
  const auto rebuilt = MeshToSdf<Grid>(ExtractSurface(projected), mask.Spacing(), 1);
  const auto mask2 = MapSparse<Occupancy>(rebuilt, [](float phi) -> uint8_t {return phi < 0;});
  Check(mask.ActiveCount() == mask2.ActiveCount(), "binary occupancy size");
  mask.ForEachActive([&](P p, uint8_t v) { Check(mask2.Sample(p) == v, "binary occupancy"); });
}
