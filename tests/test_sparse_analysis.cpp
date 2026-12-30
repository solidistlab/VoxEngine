#include "sparse_check.hpp"
#include "voxengine/field/ops/distance.h"
#include "voxengine/field/ops/measure.h"
#include <algorithm>
#include <vector>

int main() {
  using namespace veng;
  for (unsigned depth : {1u,6u}) {
    std::vector<int> seeds(7*5*depth);
    for (unsigned n=0;n<seeds.size();++n) seeds[n]=(13*n+7)%17<2;
    const auto result=depth==1 ? EuclideanDistance<2>(seeds,{7,5},{0.25,1.5})
                               : EuclideanDistance<3>(seeds,{7,5,depth},{0.25,1.5,0.75});
    for (unsigned i=0;i<seeds.size();++i) {
      double best=1e30;
      for (unsigned j=0;j<seeds.size();++j) if (seeds[j]) {
        const auto dx=(double(i/depth/5)-double(j/depth/5))*0.25;
        const auto dy=(double(i/depth%5)-double(j/depth%5))*1.5;
        const auto dz=(double(i%depth)-double(j%depth))*0.75;
        best=(std::min)(best,std::sqrt(dx*dx+dy*dy+dz*dz));
      }
      Check(result[i]==best,"exact EDT vs exhaustive search");
    }
  }
  const std::vector<int> empty(12);
  Check(std::isinf(EuclideanDistance<2>(empty,{3,4},{1,1})[0]),"no seeds");
  Reject<std::length_error>([&]{EuclideanDistance<2>(empty,{3,4},{1,1},11);});
  Reject<std::invalid_argument>([&]{EuclideanDistance<2>(empty,{3,4},{0,1});});

  Grid box(0,2);
  box.Set({-1,1,0},1);
  box.Set({0,1,0},2);
  auto m=MeasureVoxels3(box,[](float x){return x>0;});
  Check(m.cells==2 && m.volume==16 && m.area==40,"cuboid exterior");
  Check(m.centroid==Coord3d{-1,2,0},"center of mass");
  Check(std::abs(m.inertia[0][0]-32./3)<1e-12 &&
        std::abs(m.inertia[1][1]-80./3)<1e-12 && m.inertia[2][0]==0,"cuboid inertia");
  Reject<std::invalid_argument>([&]{MeasureVoxels3(box,[](float){return true;});});
}
