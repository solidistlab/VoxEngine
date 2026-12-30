#include "voxengine/tree/ops/spatial_query.h"
#include "voxengine/geom/ray_box.h"
#include <iostream>
#include <stdexcept>
#include <vector>
void Check(bool b) {if(!b) throw std::runtime_error("spatial query contract");}
int main() {
  const std::array<unsigned,4> order{3,1,2,0};std::vector<unsigned> visited;
  auto visit=[&](unsigned id,const std::array<double,2>& lo,double edge,uint32_t levels,uint32_t depth) {
    visited.push_back(id);Check(edge==8.0/(1u<<depth));
    if(!levels) {Check(lo[0]>=-4 && lo[1]>=-4);return id==13 ? veng::QueryStep::Hit : veng::QueryStep::Prune;}
    return veng::QueryStep::Descend;
  };
  const bool hit=veng::QuerySpatialTree<2>(0u,std::array<double,2>{-4,-4},8.0,2,order,visit,[](unsigned p,unsigned c){return p*4+c+1;});
  Check(hit && visited==std::vector<unsigned>({0,4,20,18,19,17,2,12,10,11,9,3,16,14,15,13}));
  unsigned descents=0;
  const bool missed=veng::QuerySpatialTree<2>(0u,std::array<double,2>{0,0},4.0,1,order,
      [](unsigned,const auto&,double,uint32_t levels,uint32_t){return levels ? veng::QueryStep::Descend : veng::QueryStep::Prune;},
      [&](unsigned,unsigned c){++descents;return c;},[](const auto& lo,double){return lo[0]==0;});
  Check(!missed && descents==2);
  bool rejected=false;
  try {
    veng::QuerySpatialTree<2>(0u,std::array<double,2>{0,0},4.0,0,order,
        [](unsigned,const auto&,double,uint32_t,uint32_t){return veng::QueryStep::Descend;},
        [](unsigned,unsigned c){return c;});
  } catch(const std::invalid_argument&) {rejected=true;}
  Check(rejected);
  const auto interval = veng::IntersectRayBox({3, 0, 1}, {-2, 0, 0}, {0, 0, 0}, {2, 3, 4});
  Check(interval.hit && interval.entry == 0.5 && interval.exit == 1.5);
  Check(interval.FirstNormal() == std::array<double, 3>{1, 0, 0});
  const auto inside = veng::IntersectRayBox({1, 1, 1}, {0, 0, -1}, {}, {2, 3, 4});
  Check(inside.hit && inside.FirstHit() == 1 && inside.FirstNormal()[2] == -1);
  const auto edge = veng::IntersectRayBox({-1, 49, 0.5}, {1, -49, 0}, {}, {1, 1, 1});
  Check(edge.hit && edge.entry == 1 && edge.exit == 1);
  Check(veng::IntersectRayBox({-1, -1, -1}, {1, 1, 1}, {}, {1, 1, 1}).entryFace == -1);
  Check(!veng::IntersectRayBox({-1, 0, 0}, {1e-13, 0, 0}, {}, {1, 1, 1}, 1e-12).hit);
  Check(!veng::IntersectRayBox({-1, 0, 0}, {-1, 0, 0}, {}, {1, 1, 1}).hit);
  const auto still = veng::IntersectRayBox({}, {}, {}, {1, 1, 1});
  Check(still.hit && !std::isfinite(still.FirstHit()) && still.exitFace == 0);
  Check(veng::RayIntersectsCube({0,0,0},8,{4,4,20},{0,0,-1},1e-6));
  Check(!veng::RayIntersectsCube({0,0,0},8,{10,4,20},{0,0,-1},1e-6));
  Check(veng::NegativeAxisRayIntersectsCube({0,0,0},8,{20,4,4},0,1e-6));
  std::cout<<"2D ordered early exit, pruning before descent and generic ray bounds passed\n";
}
