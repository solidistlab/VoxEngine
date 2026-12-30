#include "sparse_check.hpp"
#include "voxengine/field/ops/sparse.h"
#include "voxengine/gpu/d3d11.h"
#include <iostream>

template<uint32_t Side>
void CheckSide(veng::D3D11NormalMotion& gpu, float& error) {
  using Field=veng::SparseGrid3<float,Side>;
  const auto input=veng::SphereSdf<Field>({0,-1,1},2.1,1,1.5);
  const auto cpu=veng::EvolveSdf(input,1,0.7);
  const auto batched=veng::AdvanceLevelSet(input,[](P,double){return 1.;},1.,0.7,gpu,10,5);
  const auto resident=gpu.EvolveResident(input,1,0.7);
  const auto compare=[&](const Field& a,const Field& b) {
    a.ForEachActive([&](P p,float v){ error=(std::max)(error,std::abs(v-b.Sample(p))); });
  };
  compare(cpu,batched);
  compare(batched,cpu);
  compare(cpu,resident);
  compare(resident,cpu);
}

int main() {
  try {
    veng::D3D11NormalMotion gpu;
    veng::CpuNormalMotion cpu;
    std::cout << "Hardware: " << gpu.DeviceName() << std::endl;
    const auto input = veng::SphereSdf<Grid>({-1,2,3}, 6.25, 0.5, 3);
    float error = 0;
    CheckSide<4>(gpu,error);
    CheckSide<16>(gpu,error);
    CheckSide<2>(gpu,error);
    for (double s : {-1.0, 0.75}) {
      auto speed = [s](P p,double) { return p[2] < 1 ? -0.25*s : s; };
      const auto a = veng::AdvanceLevelSet(input,speed,1,0.6,cpu);
      const auto b = veng::AdvanceLevelSet(input,speed,1,0.6,gpu,10,17);
      const auto compare = [&](const Grid& x, const Grid& y) {
        x.ForEachActive([&](P p,float value) {
          error = (std::max)(error, std::abs(y.Sample(p)-value));
        });
      };
      compare(a,b);
      compare(b,a);
    }
    for (double speed : {-1.,1.}) {
      for (double duration : {0.2,0.85,2.1}) {
        const auto a=veng::EvolveSdf(input,speed,duration);
        const auto b=gpu.EvolveResident(input,speed,duration);
        a.ForEachActive([&](P p,float v){error=(std::max)(error,std::abs(b.Sample(p)-v));});
        b.ForEachActive([&](P p,float v){error=(std::max)(error,std::abs(a.Sample(p)-v));});
      }
    }
    Reject<std::length_error>([&]{gpu.EvolveResident(input,1,0.5,1);});
    Reject<std::length_error>([&]{gpu.EvolveResident(input,1,15000,512);});
    std::cout << "max absolute error " << error << '\n';
    Check(error <= 2e-6f, "GPU/CPU divergence");
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
