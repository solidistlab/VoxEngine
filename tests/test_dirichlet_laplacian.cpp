#include <voxengine/math/laplacian.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <string>
#include <tuple>

namespace {
void Check(bool ok) { if (!ok) throw std::runtime_error("Dirichlet assembly contract differs"); }
bool Bits(double a,double b) { return std::memcmp(&a,&b,8)==0; }
void NumberingAndOverflow() {
  auto map=veng::BuildSelectedIndex<int>(6,[](std::size_t i){return i==1 || i==4;});
  Check(map.count==2 && map.index==std::vector<int>({-1,0,-1,-1,1,-1}));
  unsigned emptyCalls=0;
  auto empty=veng::BuildSelectedIndex<int>(0,[&](std::size_t){++emptyCalls;return true;});
  Check(empty.count==0 && empty.index.empty() && emptyCalls==0);
  auto full=veng::BuildSelectedIndex<int8_t>(127,[](std::size_t){return true;});
  Check(full.count==127 && full.index.back()==126);
  bool failed=false;
  try { (void)veng::BuildSelectedIndex<int8_t>(128,[](std::size_t){return true;}); }
  catch(const std::length_error&) { failed=true; }
  Check(failed);
}
void AnalyticChain() {
  // The interior equations 3x - y = 4 and -x + 5y = -4 give (8/7, -4/7).
  const std::array<int,4> eq{{-1,0,1,-1}};
  const std::array<double,3> weights{{2,1,4}};
  std::vector<std::tuple<int,int,double>> entries;
  std::array<double,2> rhs{{0,0}};
  veng::AssembleDirichletLaplacian<double>(4,eq,
    [](std::size_t cell,auto visit){if(cell)visit(cell-1);if(cell<3)visit(cell+1);},
    [](std::size_t){return true;},[](std::size_t cell){return cell==0 || cell==3;},
    [](std::size_t cell){return cell==0 ? 2.0:-1.0;},
    [&](std::size_t a,std::size_t b){return weights[std::min(a,b)];},
    [&](int row,int col,double value){entries.emplace_back(row,col,value);},
    [&](int row,double value){rhs[row]+=value;},
    [](std::size_t,int,double diagonal){Check(diagonal>0);});
  Check(entries==std::vector<std::tuple<int,int,double>>({{0,1,-1},{0,0,3},{1,0,-1},{1,1,5}}));
  Check(rhs==std::array<double,2>{{4,-4}});
  const std::array<double,2> x{{8.0/7.0,-4.0/7.0}};
  Check(std::fabs(3*x[0]-x[1]-rhs[0])<1e-15);
  Check(std::fabs(-x[0]+5*x[1]-rhs[1])<1e-15);
  std::array<double,4> field{{2,99,99,-1}};
  veng::ScatterIndexedValues(4,eq,x,field);
  Check(field==std::array<double,4>{{2,x[0],x[1],-1}});
}
void RoundingAndCallbackOrder() {
  const std::array<int,4> eq{{0,-1,-1,-1}};
  const std::array<double,4> weights{{0,1e16,1,1e16}};
  double rhs=0;std::vector<std::string> trace;
  veng::AssembleDirichletLaplacian<double>(4,eq,
    [](std::size_t,auto visit){visit(1);visit(2);visit(3);},
    [&](std::size_t i){trace.push_back("a"+std::to_string(i));return true;},
    [&](std::size_t i){trace.push_back("f"+std::to_string(i));return true;},
    [&](std::size_t i){trace.push_back("v"+std::to_string(i));return i==3 ? -1.0:1.0;},
    [&](std::size_t,std::size_t i){trace.push_back("w"+std::to_string(i));return weights[i];},
    [&](int,int,double diagonal){trace.push_back("emit");Check(diagonal==2e16);},
    [&](int,double value){trace.push_back("rhs");rhs+=value;},
    [&](std::size_t,int,double){trace.push_back("validate");});
  Check(Bits(rhs,0.0));
  Check(trace==std::vector<std::string>({"a1","w1","f1","v1","rhs","a2","w2","f2","v2","rhs","a3","w3","f3","v3","rhs","validate","emit"}));
}
void SkipsAndPartialFailure() {
  const std::array<int,7> eq{{0,1,-1,-1,-1,-1,-1}};
  const std::array<double,7> weights{{0,2,0,-0.0,-1,std::numeric_limits<double>::quiet_NaN(),1}};
  std::vector<std::tuple<int,int,double>> emitted;unsigned fixedCalls=0;
  bool failed=false;
  try {
    veng::AssembleDirichletLaplacian<double>(7,eq,
      [](std::size_t,auto visit){for(std::size_t i=1;i<7;++i)visit(i);},
      [](std::size_t){return true;},
      [&](std::size_t i){++fixedCalls;return i==6;},
      [](std::size_t)->double{throw std::runtime_error("fixed failure");},
      [&](std::size_t,std::size_t i){return weights[i];},
      [&](int r,int c,double v){emitted.emplace_back(r,c,v);},
      [](int,double){Check(false);},
      [](std::size_t,int,double){Check(false);});
  } catch(const std::runtime_error& e) { Check(std::string(e.what())=="fixed failure");failed=true; }
  Check(failed && fixedCalls==2 && emitted==std::vector<std::tuple<int,int,double>>({{0,1,-2}}));
}
void InactiveAndUnmappedEdges() {
  const std::array<int,4> eq{{0,-1,-1,-1}};
  unsigned weights=0,validations=0,emitted=0;
  veng::AssembleDirichletLaplacian<double>(4,eq,
    [](std::size_t,auto visit){visit(1);visit(2);visit(3);},
    [](std::size_t i){return i!=1;},[](std::size_t){return false;},
    [](std::size_t){return 99.0;},
    [&](std::size_t,std::size_t){++weights;return 1.0;},
    [&](int r,int c,double value){++emitted;Check(r==0 && c==0 && Bits(value,0.0));},
    [](int,double){Check(false);},
    [&](std::size_t cell,int row,double value){++validations;Check(cell==0 && row==0 && Bits(value,0.0));});
  Check(weights==2 && validations==1 && emitted==1);
}
void ScatterPayloadBits() {
  uint64_t bits=UINT64_C(0x7ff8123456789012);double nan;std::memcpy(&nan,&bits,8);
  const std::array<int,4> eq{{-1,1,0,-1}};
  const std::array<double,2> x{{-0.0,nan}};std::array<double,4> out{{11,12,13,14}};
  veng::ScatterIndexedValues(4,eq,x,out);
  Check(out[0]==11 && out[3]==14 && Bits(out[1],nan) && Bits(out[2],-0.0));
}
}  // namespace
int main() {
  try {
    NumberingAndOverflow();AnalyticChain();RoundingAndCallbackOrder();SkipsAndPartialFailure();InactiveAndUnmappedEdges();ScatterPayloadBits();
    std::cout<<"selected indices, weighted Dirichlet rows, exact ordering, partial failure and scatter payloads passed\n";
  }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
