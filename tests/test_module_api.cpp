#include <voxengine/api/field.h>
#include <voxengine/api/levelset.h>
#include <voxengine/api/map.h>
#include <voxengine/api/solve.h>
#include <voxengine/api/step.h>
#include <voxengine/field/adapt/tree.h>
#include <voxengine/field/base/metric.h>
#include <voxengine/levelset/base.h>
#include <voxengine/levelset/field.h>
#include <voxengine/math/laplacian.h>
#include <voxengine/solver/adapt.h>
#include <voxengine/tree/data/leaf_block.h>
#include <voxengine/tree/data/nary_tree.h>
#include <voxengine/tree/data/node_handle.h>
#include <voxengine/tree/data/tree_topology.h>
#include <voxengine/tree/view/spatial_tree.h>
#include "reference/level_set_before.h"

#include <array>
#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
void Check(bool value) { if (!value) throw std::runtime_error("module API contract differs"); }
template <class T> bool Bits(T a,T b) { return std::memcmp(&a,&b,sizeof(T))==0; }
template <class F> void Invalid(F f) {
  bool rejected=false;
  try { f(); } catch(const std::invalid_argument&) { rejected=true; }
  Check(rejected);
}
struct Dense {
  static constexpr unsigned Dim=2;
  using Value=double;
  using Coordinate=std::array<int64_t,2>;
  struct Box { Coordinate min,max; } box;
  std::shared_ptr<const std::vector<double>> values;
  veng::GridMetric<2> metric{{0.25,0.5}};
  double outside=9;
  double Sample(const Coordinate& at) const {
    if(at[0]<box.min[0] || at[1]<box.min[1] || at[0]>=box.max[0] || at[1]>=box.max[1]) return outside;
    return (*values)[std::size_t((at[0]-box.min[0])*(box.max[1]-box.min[1])+at[1]-box.min[1])];
  }
  const Box& Domain() const { return box; }
  const auto& GetMetric() const { return metric; }
  double OutsideValue() const { return outside; }
};
struct PointSample {
  static constexpr unsigned Dim=3;
  using Value=double;
  using Coordinate=std::array<double,3>;
  double Sample(const Coordinate& p) const { return p[0]+p[1]+p[2]; }
};
void Backends() {
  auto point=veng::api::MakeField(PointSample{});
  Check(point.Sample({0.125,0.25,0.5})==0.875);
  using Block=veng::LeafBlock<4,double,2>;
  using Tree=veng::NaryTree<Block>;
  auto tree=std::make_shared<Tree>(veng::EmptyTreeTopologyTag{});
  Block block;auto values=std::make_shared<std::vector<double>>();
  for(unsigned i=0;i<16;++i) { block[i]=double(i)/8-1;values->push_back(block[i]); }
  const auto leaf=tree->CreateLeaf(block);tree->topology()->SetRoot(leaf);
  veng::SpatialTree<Block> spatial(tree,veng::GridDomain<2>{{-4,-4},2});
  auto sparse=veng::api::MakeField(spatial,veng::GridMetric<2>({0.25,0.5}),9.0);
  auto dense=veng::api::MakeField(Dense{{{-4,-4},{0,0}},values,veng::GridMetric<2>({0.25,0.5}),9});
  veng::LevelSetField<decltype(sparse)> a(sparse,{2,2,-9,9});
  veng::LevelSetField<decltype(dense)> b(dense,{2,2,-9,9});
  for(int64_t x=-5;x<=0;++x) for(int64_t y=-5;y<=0;++y) {
    Check(Bits(sparse.Sample({x,y}),dense.Sample({x,y})));
    Check(Bits(a.Sample({x,y}),b.Sample({x,y})));
  }
  Check(a.IsInside(-0.1) && !a.IsInside(0.1) && a.IsInterface(0));
  const auto halo=sparse.Around(std::array<int32_t,2>{{-4,-4}});
  Check(halo[0]==9 && halo[4]==block[0]);
  Block changed;changed.Fill(100);tree->SetLeafBlock(leaf,changed);
  Check(sparse.Sample({-4,-4})==-1 && a.Sample({-4,-4})==-1);
  tree.reset();values.reset();
  Check(dense.Sample({-4,-4})==-1 && sparse.Sample({-4,-4})==-1);
  Dense rectangular{{{-1,2},{3,4}},std::make_shared<std::vector<double>>(8,3.0),veng::GridMetric<2>({1,1}),9};
  auto rectangle=veng::api::MakeField(rectangular);
  Check(rectangle.Sample({2,3})==3 && rectangle.Sample({3,3})==9);
  rectangular.outside=std::numeric_limits<double>::infinity();
  auto bad=veng::api::MakeField(rectangular);
  Invalid([&] { veng::LevelSetField<decltype(bad)> view(bad,{1,1,-9,9}); });
}
void FrozenLevelSet() {
  using Block=veng::LeafBlock<4,float,3>;
  auto tree=std::make_shared<veng::NaryTree<Block>>(veng::EmptyTreeTopologyTag{});
  Block block;for(unsigned i=0;i<64;++i) block[i]=float(i)/16-2;
  block[0]=-0.0F;uint32_t payload=0x7fc12345u;std::memcpy(&block[1],&payload,4);
  const auto leaf=tree->CreateLeaf(block);tree->topology()->SetRoot(leaf);
  veng::SpatialTree<Block> spatial(tree,veng::GridDomain<3>{{-4,0,0},2});
  layer_before::LevelSetView<Block> before(spatial,layer_before::GridMetric<3>({1,2,3}),{4,4,-9,9},9);
  veng::TreeFieldView<Block> field(spatial,veng::GridMetric<3>({1,2,3}),9);
  auto after=veng::api::MakeLevelSet(field,{4,4,-9,9});
  for(int64_t x=-5;x<=0;++x) for(int64_t y=-1;y<=4;++y) for(int64_t z=-1;z<=4;++z)
    Check(Bits(before.Sample({x,y,z}),after.Sample({x,y,z})));
  for(int32_t x=-4;x<0;++x) {
    auto a=before.Around({x,0,0}),b=after.Around(veng::Coord3i{x,0,0});
    Check(std::memcmp(a.data(),b.data(),sizeof(a))==0);
  }
  Block changed;changed.Fill(10);tree->SetLeafBlock(leaf,changed);
  tree->topology()->SetRoot(veng::NodeHandle::Invalid());
  Check(Bits(before.Sample({-4,0,0}),after.Sample({-4,0,0})));
  Check(before.ReadView().GetRoot()==field.ReadView().GetRoot());
  Check(before.Domain().min==after.Domain().min && before.Domain().extent==after.Domain().extent);
  Check(before.GetMetric().Spacing()==after.GetMetric().Spacing());
  Check(before.GetBand().NegativeFar()==after.GetBand().NegativeFar());
}
void SolvePoisson() {
  // Two-point Poisson problem. Jacobi converges to (1, 1) with residual 2^-n.
  std::array<int,4> equation{{-1,0,1,-1}};
  std::array<std::array<double,2>,2> matrix{};std::array<double,2> rhs{{1,1}};
  veng::AssembleDirichletLaplacian<double>(4,equation,
    [](std::size_t i,auto visit){if(i)visit(i-1);if(i<3)visit(i+1);},
    [](std::size_t){return true;},[](std::size_t i){return i==0 || i==3;},
    [](std::size_t){return 0.0;},[](std::size_t,std::size_t){return 1.0;},
    [&](int r,int c,double v){matrix[r][c]+=v;},[&](int r,double v){rhs[r]+=v;},
    [](std::size_t,int,double v){Check(v>0);});
  std::array<double,2> x{};std::size_t observations=0;
  auto info=veng::api::Solve({100,1e-10,0},1.0,
    [&](std::size_t i){
      Check(i==observations+1);
      std::array<double,2> next{{(rhs[0]-matrix[0][1]*x[1])/matrix[0][0],
                                 (rhs[1]-matrix[1][0]*x[0])/matrix[1][1]}};
      x=next;return std::fabs(matrix[0][0]*x[0]+matrix[0][1]*x[1]-rhs[0]);
    },[&](const auto& result){++observations;Check(result.iterations==observations);return true;});
  Check(info.status==veng::api::SolveStatus::Converged && info.iterations==34);
  Check(Bits(x[0],1-std::ldexp(1.0,-34)) && Bits(x[0],x[1]));
  Check(Bits(info.residual,std::ldexp(1.0,-34)));
}
void IterationPolicies() {
  using Status=veng::api::SolveStatus;
  unsigned calls=0;
  auto step=[&](std::size_t){++calls;return 1.0;};
  Check(veng::api::Solve({0,0,0},1,step).status==Status::IterationLimit && calls==0);
  Check(veng::api::Solve({10,0,0},0,step).status==Status::Converged && calls==0);
  for(double value:{std::numeric_limits<double>::infinity(),-std::numeric_limits<double>::infinity(),std::numeric_limits<double>::quiet_NaN()})
    Check(veng::api::Solve({10,0,0},value,step).status==Status::NonFiniteResidual && calls==0);
  auto stopped=veng::api::Solve({10,0,0},1,step,[](const auto&){return false;});
  Check(stopped.status==Status::Stopped && stopped.iterations==1);
  auto limit=veng::api::Solve({2,0,0},1,step);Check(limit.status==Status::IterationLimit && limit.iterations==2);
  Invalid([&]{(void)veng::api::Solve({1,-1,0},1,step);});
  Invalid([&]{(void)veng::api::Solve({1,0,0},-1,step);});
  Invalid([&]{(void)veng::api::Solve({1,0,0},1,[](std::size_t){return -1.0;});});
  auto bad=veng::api::Solve({2,0,0},1,[](std::size_t){return std::numeric_limits<double>::quiet_NaN();});
  Check(bad.status==Status::NonFiniteResidual && bad.iterations==1);
  auto moveOnly=[p=std::make_unique<int>(0)](std::size_t) mutable {return ++*p==2 ? 0.0:1.0;};
  Check(veng::api::Solve({3,0,0},1,std::move(moveOnly)).iterations==2);
  bool thrown=false;unsigned completed=0;
  try {(void)veng::api::Solve({3,0,0},1,[&](std::size_t i){++completed;if(i==2)throw std::runtime_error("step");return 1.0;});}
  catch(const std::runtime_error& e){thrown=std::string(e.what())=="step";}
  Check(thrown && completed==2);
}
void PolicyEntries() {
  std::vector<unsigned> directions;
  veng::api::SweepDirections(3u,9u,[&](unsigned i){directions.push_back(i);return i<5;});
  Check(directions==std::vector<unsigned>({3,4,5}));
  std::vector<unsigned> observed;
  auto state=veng::api::Sweep(1u,2u,8u,
    [](unsigned value,unsigned i){return std::make_pair(value+i,i);},
    [&](unsigned value,unsigned residual,unsigned i){Check(i==residual);observed.push_back(value);},
    [](unsigned residual){return residual==4;});
  Check(state==10 && observed==std::vector<unsigned>({3,6,10}));
  unsigned attempts=0,rejected=0;
  auto adaptive=veng::api::AdaptiveStep(8u,
    [&](unsigned selection){++attempts;return selection;},
    [](unsigned selection,unsigned){return selection<=2;},
    [](bool accepted,uint32_t){return accepted ? veng::Rk2AttemptDisposition::ApplyStep2 : veng::Rk2AttemptDisposition::Retry;},
    [](unsigned value){return value/2;},
    [&](uint32_t count){rejected=count;});
  Check(adaptive.accepted && adaptive.value==2 && adaptive.selection==2 && attempts==3 && rejected==2);
  std::array<double,3> values{{-0.0,1.25,2.5}},copy{};
  veng::api::MapValues(values.begin(),values.end(),copy.begin(),[](double value){return value;});
  Check(std::memcmp(values.data(),copy.data(),sizeof(values))==0);
  Dense source{{{-1,2},{3,4}},std::make_shared<std::vector<double>>(8,-0.5),veng::GridMetric<2>({1,1}),9};
  auto levelset=veng::api::MakeLevelSet(veng::api::MakeField(source),veng::LevelSetBand<double>(1,1,-9,9));
  Check(levelset.IsInside(levelset.Sample({0,2})) && levelset.OutsideValue()==9);
  unsigned completed=0;
  bool thrown=false;
  try {
    (void)veng::api::Sweep(0u,0u,4u,
      [&](unsigned v,unsigned i){++completed;if(i==2)throw std::runtime_error("sweep");return std::make_pair(v+1,i);},
      [](unsigned,unsigned,unsigned){},[](unsigned){return false;});
  } catch(const std::runtime_error& e) {thrown=std::string(e.what())=="sweep";}
  Check(thrown && completed==3);
}
}
int main() {
  try { Backends();FrozenLevelSet();SolvePoisson();IterationPolicies();PolicyEntries();
    std::cout<<"5 module API groups: field backends, frozen LevelSet, analytic Poisson and public control policies passed\n";
  } catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
}
