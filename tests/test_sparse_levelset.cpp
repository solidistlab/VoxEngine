#include "sparse_check.hpp"
#include "voxengine/levelset/motion.h"
#include "voxengine/levelset/redistance.h"

int main() {
  const auto sphere = veng::SphereSdf<Grid>({3,0,0}, 5, 0.5, 3);
  const auto grow = veng::EvolveSdf(sphere, 1, 0.5);
  const auto shrink = veng::EvolveSdf(sphere, -1, 0.5);
  Check(std::abs(grow.Sample({17,0,0})) < 0.03, "positive normal speed");
  Check(std::abs(shrink.Sample({15,0,0})) < 0.08, "negative normal speed");
  Check(sphere.Sample({16,0,0}) == 0, "input mutated");
  veng::CpuNormalMotion cpu;
  const auto half = veng::AdvanceLevelSet(sphere,
      [](P p,double) { return p[0] > 0 ? 1.0 : 0.0; }, 1, 0.5, cpu, 12, 1);
  Check(half.Sample({-4,0,0}) == 0 && half.Sample({17,0,0}) == grow.Sample({17,0,0}),
        "spatial speed");
  Reject<std::domain_error>([&] {
    veng::AdvanceLevelSet(sphere, [](P,double){return 2;}, 1, 0.5, cpu);
  });
  Reject<std::length_error>([&]{veng::EvolveSdf(sphere, 1, 5, 2);});
  Grid scaled(9,0.5);
  sphere.ForEachActive([&](P p, float v) { scaled.Set(p, 3*v); });
  const auto restored = veng::ReinitializeSdf(scaled, 2);
  Check(restored.Sample({16,0,0}) == 0 && std::abs(restored.Sample({18,0,0}) - 1) < 1e-5,
        "interface location");
  Check(restored.Sample({6,0,0}) == -2 && restored.Sample({80,0,0}) == 2, "band truncation");
  Grid single(1);
  single.Set({0,0,0}, -1);
  const auto in = veng::ReinitializeSdf(single, 2);
  Check(in.Sample({0,0,0}) < 0 && in.Sample({1,0,0}) == 0.5f, "missing neighbor");
  Reject<std::length_error>([&]{veng::ReinitializeSdf(scaled, 2, 1);});
}
