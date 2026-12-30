#include "voxengine/core/union_find.h"
#include "voxengine/field/ops/connect.h"
#include "voxengine/geom/box_faces.h"
#include <iostream>
#include <queue>
#include <random>
#include <stdexcept>
void Check(bool value) { if(!value) throw std::runtime_error("connectivity contract"); }
int main() {
  std::mt19937 rng(3071);
  for(unsigned trial=0;trial<1000;++trial) {
    std::array<bool,64> active{};
    for(auto& x:active) x=(rng()%4)!=0;
    const auto labels=veng::LabelBlockComponents<4,3,uint8_t>([&](std::size_t i){return active[i];},{16,4,1});
    // Cross-check with flood fill. Rejected cells stay separate.
    std::array<int,64> expected{};expected.fill(-1);int component=0;
    for(int i=0;i<64;++i) if(expected[i]<0) {
      std::queue<int> q;q.push(i);expected[i]=component;
      while(!q.empty()) {
        const int at=q.front();q.pop();
        if(!active[at]) continue;
        for(int stride:{1,4,16}) for(int sign:{-1,1}) {
          if((sign<0 && (at/stride)%4==0)||(sign>0 && (at/stride)%4==3)) continue;
          const int next=at+sign*stride;
          if(active[next] && expected[next]<0) {expected[next]=component;q.push(next);}
        }
      }
      ++component;
    }
    for(int i=0;i<64;++i) for(int j=0;j<64;++j)
      Check((labels[i]==labels[j])==(expected[i]==expected[j]));
  }
  std::array<std::size_t,6> parents{0,0,1,2,3,5};
  Check(veng::FindSetCompressed(parents,std::size_t{4})==0 && parents[4]==0);
  veng::JoinSetsDirected(parents,std::size_t{0},std::size_t{5});
  Check(veng::FindSetHalving(parents,std::size_t{3})==5);
  for(std::size_t stride:{1,4,16}) {
    unsigned count=0;
    veng::VisitNegativeBlockFace<4,64>(stride,[&](std::size_t i,std::size_t opposite){Check((i/stride)%4==0 && opposite==i+3*stride);++count;});
    Check(count==16);
  }
  const auto planar=veng::LabelBlockComponents<2,2,uint8_t>([](std::size_t i){return i!=1;},{2,1});
  Check(planar[0]==planar[2] && planar[2]==planar[3] && planar[1]!=planar[0]);
  std::cout<<"1000 independent flood fills, directed union, 2D labels, face pairs passed\n";
}
