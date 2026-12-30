#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <set>
#include <stdexcept>
#include <type_traits>
#include <vector>

#include "voxengine/core/coord_types.h"
#include "voxengine/core/grid_index.h"

namespace veng {

// Partition inclusive source bounds at parent block boundaries.
// Each visit receives clipped input bounds and aligned parent block origins.
template<class Visit>
void VisitCoarseningTiles3(Coord3i lo, Coord3i hi, int blockSize, int blocksPerTile, Visit visit) {
  if (blockSize<=0 || blocksPerTile<=0 || blockSize>32768 || blocksPerTile>32768)
    throw std::invalid_argument("invalid reduction tile size");
  const int64_t step=int64_t(blockSize)*blocksPerTile;
  Coord3i first{},last{},begin{},end{},srcLo{},srcHi{};
  for (int a=0;a<3;++a) {
    if (hi[a]<lo[a]) throw std::invalid_argument("empty reduction bounds");
    first[a]=AlignDown(FloorDiv(lo[a],2),blockSize);
    last[a]=AlignDown(FloorDiv(hi[a],2),blockSize);
  }
  const auto loop=[&](auto&& self,int a)->void {
    if (a==3) {visit(srcLo,srcHi,begin,end); return;}
    for (int64_t b=first[a];b<=last[a];b+=step) {
      begin[a]=int32_t(b);
      end[a]=int32_t((std::min)(int64_t(last[a]),b+step-blockSize));
      srcLo[a]=int32_t((std::max)(int64_t(lo[a]),2*b));
      srcHi[a]=int32_t((std::min)(int64_t(hi[a]),2*(b+step)-1));
      self(self,a+1);
    }
  };
  loop(loop,0);
}

// Parent i covers children 2i and 2i+1 along each axis. Z varies fastest.
template<class Read, class Reduce>
auto ReduceOctet3(int32_t x, int32_t y, int32_t z, Read read, Reduce reduce) {
  using T = std::decay_t<decltype(read(x,y,z))>;
  std::array<T,8> children{};
  for (int c = 0; c < 8; ++c)
    children[c] = read(2*int64_t(x) + (c>>2), 2*int64_t(y) + ((c>>1)&1), 2*int64_t(z) + (c&1));
  return reduce(children);
}

template<class Grid, class Reduce>
Grid CoarsenGrid3(const Grid& input, Reduce reduce) {
  using T = typename Grid::Value;
  static_assert(Grid::Side == 1 || Grid::Side % 2 == 0);
  std::array<T,8> outside;
  outside.fill(input.OutsideValue());
  Grid result(reduce(outside), 2*input.Spacing());
  std::set<Coord3i> parents;
  input.ForEachBlock([&](Coord3i k, const auto&) {
    for (auto& i : k) i = FloorDiv(i,2);
    parents.insert(k);
  });
  constexpr int side = Grid::Side;
  if constexpr (side == 1) {
    for (auto key:parents) {
      result.Set(key,ReduceOctet3(key[0],key[1],key[2],[&](int64_t x,int64_t y,int64_t z) {
        return input.Sample({int32_t(x),int32_t(y),int32_t(z)});
      },reduce));
    }
    return result;
  }
  constexpr int half = side/2;
  auto storage=std::make_unique<typename Grid::Block>();
  auto& block=*storage;
  for (auto key : parents) {
    block.Fill(result.OutsideValue());
    for (int c=0;c<8;++c) {
      const int x=c/4, y=c/2%2, z=c%2;
      const auto* source=input.FindBlock({2*key[0]+x,2*key[1]+y,2*key[2]+z});
      if (!source) continue;
      const auto read=[&](int64_t i,int64_t j,int64_t k) {
        return (*source)[static_cast<uint32_t>((i*side+j)*side+k)];
      };
      for (int i=0;i<half;++i)
        for (int j=0;j<half;++j)
          for (int k=0;k<half;++k) {
            const auto offset=((x*half+i)*side+y*half+j)*side+z*half+k;
            block[offset]=ReduceOctet3(i,j,k,read,reduce);
          }
    }
    result.SetBlock(key,block);
  }
  return result;
}

struct CellAverage3 {
  template<class T>
  T operator()(const std::array<T,8>& values) const {
    static_assert(std::is_floating_point_v<T>);
    if (std::all_of(values.begin()+1,values.end(),[&](T x){return x==values[0];}))
      return values[0];
    double mean = 0;
    for (T x : values) mean += double(x)*0.125;
    return static_cast<T>(mean);
  }
};

template<class Grid, class Reduce = CellAverage3>
std::vector<Grid> GridPyramid3(const Grid& input, unsigned levels, Reduce reduce = {}) {
  if (!levels || levels > 33) throw std::invalid_argument("expected 1 to 33 levels");
  std::vector<Grid> result{input};
  while (result.size() < levels) result.push_back(CoarsenGrid3(result.back(),reduce));
  return result;
}

}  // namespace veng
