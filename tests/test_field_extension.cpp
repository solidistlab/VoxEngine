#include "voxengine/field/ops/extend.h"
#include "voxengine/math/weighted_sum.h"
#include <iostream>
#include <stdexcept>
void Check(bool b) {if(!b) throw std::runtime_error("field dependency contract");}
int main() {
  std::array<std::array<double,2>,6> values{{{3,9},{0,0},{0,0},{0,0},{0,0},{7,1}}};
  std::array<bool,6> visited{};
  auto run=[&](int at) {
    veng::ResolveFieldDependencies(at,[&](int i){if(visited[i])return false;visited[i]=true;return true;},
      [](int i) {
        veng::FieldDependencies<int,double,2> edges;
        if(i==0 || i==5) return edges;
        if(i==1) {edges.mode=veng::FieldDependencyMode::Copy;edges.entries[0]={0,0};edges.count=1;}
        else {edges.mode=veng::FieldDependencyMode::Combine;edges.entries[0]={i-1,1};edges.entries[1]={5,3};edges.count=2;}
        return edges;
      },[&](int i){return values[i];},[&](int i,const auto& v){values[i]=v;},
      []{return veng::WeightedFieldSum<double,2>{};},[](auto& a,const auto& v,double w){a.Add(v,w);},
      [](const auto& a){auto v=a.weighted;for(auto& x:v)x/=a.weightSum;return v;});
  };
  run(4);
  Check(values[1]==values[0]);
  for(unsigned i=2;i<5;++i) for(unsigned c=0;c<2;++c)
    Check(values[i][c]==(values[i-1][c]+3*values[5][c])/4);
  veng::WeightedFieldSum<float,1> scalar;scalar.Add({2},1);scalar.Add({6},3);
  Check(scalar.weighted[0]/scalar.weightSum==5);
  std::cout<<"independent vector-field propagation, keep/copy/combine and scalar weighted sum passed\n";
}
