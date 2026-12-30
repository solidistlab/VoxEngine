#include "voxengine/api/step.h"
#include "voxengine/field/ops/walk.h"
#include "voxengine/solver/wave.h"
#include "voxengine/tree/walk/sweep.h"
#include <algorithm>
#include <iostream>
#include <stdexcept>
#include <vector>
void Check(bool b) {if(!b) throw std::runtime_error("sweep ordering contract");}
static void CheckOctantSweeps() {
  constexpr auto orders = veng::kPairedOctantSweeps;
  constexpr std::array<veng::OctantOrder, 8> expected{{
      {7, 6, 5, 3, 4, 2, 1, 0}, {0, 1, 2, 4, 3, 5, 6, 7},
      {5, 4, 7, 1, 6, 0, 3, 2}, {2, 3, 0, 6, 1, 7, 4, 5},
      {6, 7, 4, 2, 5, 3, 0, 1}, {1, 0, 3, 5, 2, 4, 7, 6},
      {4, 5, 6, 0, 7, 1, 2, 3}, {3, 2, 1, 7, 0, 6, 5, 4}}};
  Check(orders == expected);
  for (const auto& order : orders) {
    std::array<int, 3> direction{1, 1, 1};
    for (auto child : order) {
      if (!child) break;
      if (child == 4) direction[0] = 2;
      if (child == 2) direction[1] = 2;
      if (child == 1) direction[2] = 2;
    }
    Check(veng::OctantSweepDirection(order, 1, 2) == direction);
    std::array<bool, 8> published{};
    std::size_t visited = 0;
    std::size_t waves = 0;
    veng::ForEachOctantWave(order, [&](veng::OctantWave group) {
      const auto* wave = group.children;
      const auto size = group.size;
      Check(group.last == (waves == 3));
      Check(size == ((waves == 0 || waves == 3) ? 1 : 3));
      for (unsigned i = 0; i < size; ++i) {
        Check(wave[i] == order[visited++]);
        for (int bit : {4, 2, 1})
          if ((wave[i] ^ order[0]) & bit) Check(published[wave[i] ^ bit]);
      }
      for (unsigned i = 0; i < size; ++i) published[wave[i]] = true;
      ++waves;
    });
    Check(waves == 4 && visited == 8);
  }
  try {
    veng::MakeOctantOrder(8);
    throw std::runtime_error("invalid octant accepted");
  } catch (const std::invalid_argument&) {}
}
int main() {
  CheckOctantSweeps();
  for(unsigned direction=0;direction<8;++direction) {
    std::vector<std::array<int32_t,3>> actual,expected;
    std::array<bool,3> reverse{bool(direction&4),bool(direction&2),bool(direction&1)};
    veng::ForEachSweepCell<3,4>(reverse,[&](auto at){actual.push_back(at);});
    for(int x=0;x<4;++x)for(int y=0;y<4;++y)for(int z=0;z<4;++z)
      expected.push_back({reverse[0]?3-x:x,reverse[1]?3-y:y,reverse[2]?3-z:z});
    Check(actual==expected);
  }
  std::array<int,16> field{};field[0]=1;
  veng::ForEachSweepCell<2,4>({false,false},[&](const auto& at){if(at[1])field[at[0]*4+at[1]]=field[at[0]*4+at[1]-1]+1;});
  Check(field[3]==4); // Must see the previous write.
  unsigned completed=0;
  veng::api::SweepDirections(3u,20u,[&](unsigned sweep){Check(sweep==3+completed);++completed;return completed<4;});
  Check(completed==4);
  veng::SweepOrdering<2> ordering{3,{true,false}};
  std::vector<std::array<uint32_t,2>> cells;
  for(uint32_t x=0;x<4;++x)for(uint32_t y=0;y<4;++y)cells.push_back({x,y});
  std::sort(cells.begin(),cells.end(),[&](auto a,auto b){return ordering.Less(a,b);});
  unsigned groups=0;std::size_t visited=0;
  veng::ForEachWavefrontGroup(cells.size(),[&](auto i){return ordering.Rank(cells[i]);},[&](auto begin,auto end){
    Check(begin==visited);for(auto i=begin;i<end;++i)Check(ordering.Rank(cells[i])==groups);visited=end;++groups;
  });
  Check(groups==7 && visited==16);
  bool rejected=false;
  try{veng::ForEachSweepCell<2,2>({false,false},[](auto){},{0,0});}catch(const std::invalid_argument&){rejected=true;}Check(rejected);
  std::cout<<"8 directional traversals, immediate Gauss-Seidel writes, stopping and wavefront barriers passed\n";
}
