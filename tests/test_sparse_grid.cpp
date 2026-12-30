#include "sparse_check.hpp"
#include "voxengine/api/field.h"
#include "voxengine/field/ops/sparse.h"

int main() {
  Grid grid(3, 0.5);
  grid.Set({-8,1,2}, 1);
  grid.Set({-9,1,2}, 2);
  grid.Set({1000000000,0,0}, 6);
  auto view = veng::api::MakeField(grid);
  Check(grid.BlockCount() == 3 && grid.ActiveCount() == 3, "sparse footprint");
  grid.Set({-8,1,2}, 3);
  Check(view.Sample({-8,1,2}) == 1 && grid.BlockCount() == 2, "copy on write");
  grid.Set({-8,1,2}, 1);
  Grid::Halo halo{};
  grid.ReadHalo({-1,0,0}, halo);
  Check(halo[23] == 2 && halo[123] == 1, "cross block halo");
  Check(veng::SampleGrid3(grid, {-4.25,0.5,1}) == 1.5, "linear");
  Check(veng::SampleGrid3(grid, {-4.25,0.5,1}, veng::GridFilter::Nearest) == 1, "nearest");
  const auto fine = veng::ResampleGrid3(grid, 0.25);
  Check(fine.Sample({-17,2,4}) == 1.5 && fine.Sample({2000000000,0,0}) == 6, "sparse resampling");
  Check(fine.BlockCount() < 32, "allocated distant gap");
  Reject<std::length_error>([&] { veng::ResampleGrid3(grid, 0.25, veng::GridFilter::Linear, 512); });
  Reject<std::invalid_argument>([] { Grid bad(0,-1); });
  Reject<std::invalid_argument>([&] { grid.Set({}, std::numeric_limits<float>::infinity()); });
  const auto a = veng::SphereSdf<Grid>({-2,0,0}, 3, 1, 4);
  const auto b = veng::SphereSdf<Grid>({2,0,0}, 3, 1, 4);
  const auto u = veng::BooleanSdf(a,b,veng::SparseBoolean::Union);
  const auto i = veng::BooleanSdf(a,b,veng::SparseBoolean::Intersection);
  const auto d = veng::BooleanSdf(a,b,veng::SparseBoolean::Difference);
  for (int x = -11; x <= 11; ++x) {
    P p{x,0,0};
    Check(u.Sample(p) == (std::min)(a.Sample(p),b.Sample(p)), "union");
    Check(i.Sample(p) == (std::max)(a.Sample(p),b.Sample(p)), "intersection");
    Check(d.Sample(p) == (std::max)(a.Sample(p),-b.Sample(p)), "difference");
  }
  Reject<std::invalid_argument>([&]{veng::BooleanSdf(a,grid,veng::SparseBoolean::Union);});
  using Labels = veng::SparseGrid3<uint8_t>;
  Labels labels;
  labels.Set({-1,2,3}, 17);
  Check(veng::ResampleGrid3(labels,0.5,veng::GridFilter::Nearest).Sample({-2,4,6}) == 17, "label");
  Reject<std::invalid_argument>([&]{veng::ResampleGrid3(labels,2);});
  Labels other;
  other.Set({-1,2,3}, 5);
  other.Set({0,2,3}, 9);
  Check(veng::BooleanMask(labels,other,veng::SparseBoolean::Union).ActiveCount() == 2, "mask union");
  Check(veng::BooleanMask(labels,other,veng::SparseBoolean::Intersection).Sample({-1,2,3}) == 1,
        "mask intersection");
  Check(!veng::BooleanMask(labels,other,veng::SparseBoolean::Difference).BlockCount(), "mask minus");
  veng::SparseGrid3<double> decimal(0.1);
  decimal.Set({}, 1);
  Check(veng::ResampleGrid3(decimal,0.7).ActiveCount() == 27, "preserve constant background");
  Reject<std::invalid_argument>([]{veng::SphereSdf<Grid>({}, 1, 1, 1e200);});
}
