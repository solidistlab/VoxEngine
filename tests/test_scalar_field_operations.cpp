#include <voxengine/math/hamilton_jacobi.h>
#include <voxengine/math/arrival_time.h>
#include <voxengine/math/time_step.h>
#include <voxengine/solver/adapt.h>
#include <voxengine/field/adapt/tree_ops.h>
#include <voxengine/api/step.h>
#include <voxengine/field/ops/region.h>
#include <voxengine/field/ops/extend.h>
#include <voxengine/math/weighted_sum.h>
#include <voxengine/math/eno2.h>
#include <voxengine/math/rk2.h>
#include <voxengine/tree/data/nary_tree.h>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

namespace {
void Check(bool value,const char* text) { if (!value) throw std::runtime_error(text); }
void Numeric() {
  std::array<veng::OneSidedDerivativePair<double>,3> derivatives{{{1,1},{2,2},{2,2}}};
  Check(veng::NormalMotionLaxFriedrichs3(derivatives,2.0,{3,4,5})==6.0,"linear plane flux");
  derivatives={{{1,3},{1,1},{1,1}}};
  Check(veng::NormalMotionLaxFriedrichs3(derivatives,1.0,{2,3,4})==std::sqrt(6.0)+2.0,
        "local dissipation changed sign or magnitude");
  const auto bounds=veng::NormalMotionSpeedBounds3(-2.0,std::array<double,3>{-1,2,-3});
  Check(bounds.effective==6 && bounds.actual==2,"characteristic speed bounds");
  std::array<double,6> times{};std::array<double,6> rates;rates.fill(1);
  const auto arrival=veng::SolveDirectionalArrival3(100,times,rates,100.0);
  Check(std::fabs(arrival.time-std::sqrt(1.0/3.0))<1e-14 && arrival.lower==0,
        "isotropic arrival time");
  rates.fill(0);
  Check(veng::SolveDirectionalArrival3(25,times,rates,100.0).time==25,"zero-rate arrival changed");
}

void Adaptive() {
  const veng::AdaptiveStepLimits<double,float> limits{2.0,1.0f,false,0};
  const auto selected=veng::SelectCflTimestep(limits,2.0f,2.0f);
  Check(selected.retainedDt==0.5 && selected.leafDt==0.5f && !selected.done,"CFL selection");
  Check(veng::SelectCflTimestep(limits,0.0f,0.0f).done,"stationary field must stop");
  bool rejected=false;
  try { (void)veng::SelectCflTimestep(limits,0.0f,1.0f); }
  catch (const std::invalid_argument&) { rejected=true; }
  Check(rejected,"invalid effective speed accepted");
  unsigned calls=0,retries=0;
  auto result=veng::api::AdaptiveStep(selected,
      [&](const auto&) { return ++calls==1 ? 4.0f : 2.0f; },
      [&](const auto& step,float speed) { return veng::AcceptCflTimestep(limits,step.retainedDt,speed); },
      [](bool ok,uint32_t attempt) { return veng::ClassifyRk2Attempt(ok,attempt,2,
          veng::Rk2AttemptDisposition::ApplyStep2ThenThrow,veng::Rk2AttemptDisposition::ReturnWithoutStep2); },
      [&](float speed) { return veng::RetryCflTimestep(limits,speed); },
      [&](uint32_t count) { retries=count; });
  Check(result.accepted && result.selection.retainedDt==0.25 && retries==1 && calls==2,"retry sequence");
  calls=0;
  auto failed=veng::api::AdaptiveStep(selected,
      [&](const auto&) { ++calls;return 9.0f; },[](const auto&,float) { return false; },
      [](bool ok,uint32_t attempt) { return veng::ClassifyRk2Attempt(ok,attempt,1,
          veng::Rk2AttemptDisposition::ApplyStep2ThenThrow,veng::Rk2AttemptDisposition::ReturnWithoutStep2); },
      [&](float speed) { return veng::RetryCflTimestep(limits,speed); },[](uint32_t) {});
  Check(!failed.accepted && calls==2 && failed.retries==2 && failed.selection.retainedDt==1.0/9.0,
        "retry exhaustion must retain the final reduced timestep");
}

void Rk2Field() {
  const std::array<double,1> initial{1.0};
  const veng::AdaptiveStepLimits<double,double> limits{0.25,1.0,true,0.25};
  auto result=veng::api::AdaptiveStep(veng::SelectCflTimestep(limits,1.0,1.0),
      [&](const auto& chosen) {
        std::array<double,1> first;
        veng::RungeKutta2Stage1(initial.begin(),initial.end(),initial.begin(),chosen.leafDt,first.begin());
        return first;
      },[](const auto&,const auto&) { return true; },
      [](bool,uint32_t) { return veng::Rk2AttemptDisposition::ApplyStep2; },
      [&](const auto&) { return veng::RetryCflTimestep(limits,1.0); },[](uint32_t) {});
  std::array<double,1> output;
  veng::RungeKutta2Stage2(initial.begin(),initial.end(),result.value.begin(),result.value.begin(),
                        result.selection.leafDt,output.begin());
  Check(output[0]==1.28125,"field RK2 does not match the analytic exponential Taylor step");
}

template<uint32_t Dim> void SparseMap() {
  using Source=veng::NaryTree<veng::LeafBlock<2,float,Dim>>;
  using Output=veng::NaryTree<veng::LeafBlock<2,uint8_t,Dim>>;
  Source source;typename Source::Block block;
  for (uint32_t i=0;i<Source::Block::TOTAL_CELLS;++i) block[i]=float(i)-2.0f;
  const auto leaf=source.CreateLeaf(block);
  std::array<veng::NodeHandle,Source::N> children;children.fill(leaf);
  const auto root=source.BuildInternal(children);source.topology()->SetRootDirect(root);
  Output output;const auto unpublished=output.GetRoot();
  const auto mapped=veng::MapSparseFieldValues(output,source,root,
      [](float value) { return uint8_t(std::fabs(value)<=1.0f); });
  Check(output.GetRoot()==unpublished,"field operation implicitly published a root");
  const auto outLeaf=output.LookupNode(mapped)->GetChild(0);
  for (uint32_t i=0;i<Output::N;++i)
    Check(output.LookupNode(mapped)->GetChild(i)==outLeaf,"field map lost shared subtrees");
  for (uint32_t i=0;i<Output::Block::TOTAL_CELLS;++i)
    Check((*output.GetLeafBlock(outLeaf))[i]==uint8_t(std::fabs(block[i])<=1.0f),"scalar/label map");
  Check(source.GetRoot()==root && (*source.GetLeafBlock(leaf))[0]==-2.0f,"field map changed source");
}

template<std::size_t Dim> void Region() {
  constexpr int side=4;
  constexpr std::size_t cells=Dim==2 ? 16:64;
  std::array<int,cells> source{},output{};
  const auto index=[=](const auto& at) { std::size_t value=0;for(auto x:at)value=value*side+std::size_t(x);return value; };
  std::array<int32_t,Dim> center{};center.fill(1);source[index(center)]=7;
  std::array<int32_t,Dim> fixed{};source[index(fixed)]=5;
  veng::ExpandRegionStencil<Dim,side>(
      [&](const auto& at) { for (auto x:at)if(x<0 || x>=side)return -1;return source[index(at)]; },
      [](int value) {return value==0;},[](int value) {return value==7;},
      [](int) {return 9;},[&](const auto& at,int value) {output[index(at)]=value;});
  for (std::size_t i=0;i<cells;++i) {
    auto digits=i;bool adjacent=true;
    for(std::size_t axis=0;axis<Dim;++axis) {const auto x=int(digits%side);digits/=side;adjacent=adjacent && std::abs(x-1)<=1;}
    const int expected=source[i] ? source[i] : (adjacent ? 9:0);
    Check(output[i]==expected,"region growth was not a synchronous stencil pass");
  }
}

void DependencyFailureOrder() {
  std::array<int,4> values{0,1,2,9};std::array<bool,4> visited{};
  bool failed=false;
  try {
    veng::ResolveFieldDependencies(0,
        [&](int at) {if(visited[at])return false;visited[at]=true;return true;},
        [](int at) {veng::FieldDependencies<int,int,2> d;
          if(at==0){d.mode=veng::FieldDependencyMode::Combine;d.entries={{{1,1},{2,1}}};d.count=2;}
          if(at==1){d.mode=veng::FieldDependencyMode::Copy;d.entries[0]={3,1};d.count=1;}return d;},
        [&](int at){return values[at];},[&](int at,int value){values[at]=value;},
        []{return 0;},[](int& sum,int value,int){sum+=value;},[](int sum){return sum;},
        [](int at,const auto&,std::size_t slot){if(at==0 && slot==1)throw std::runtime_error("stop");});
  } catch(const std::runtime_error&){failed=true;}
  Check(failed && values[1]==9 && values[0]==0 && !visited[2],"dependency validation moved before earlier updates");
}

void Sweeps() {
  std::vector<uint32_t> order;
  const auto result=veng::api::Sweep(1,2,6,
      [](int state,uint32_t index){return std::make_pair(state+int(index),6-index);},
      [&](int,const auto&,uint32_t index){order.push_back(index);},
      [](uint32_t residual){return residual<=2;});
  Check(result==10 && order==std::vector<uint32_t>({2,3,4}),"field sweep observation/convergence order");
}
}
int main() {try{
  Numeric();Adaptive();Rk2Field();SparseMap<2>();SparseMap<3>();Region<2>();Region<3>();DependencyFailureOrder();Sweeps();
  std::cout<<"scalar field operations: analytic flux/arrival, adaptive RK2, sparse maps, regions and dependency order passed\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
