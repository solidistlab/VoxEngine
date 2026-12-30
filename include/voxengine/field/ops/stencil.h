#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <set>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

#include "voxengine/core/block_layout.h"
#include "voxengine/field/ops/sparse.h"

namespace veng {

using BlockKeys3 = std::set<Coord3i>;

// Compare shared snapshots. A replaced block may be reported even if its values match.
template<class Grid>
BlockKeys3 ChangedBlocks3(const Grid& before, const Grid& after) {
  if (before.Spacing()!=after.Spacing() || before.OutsideValue()!=after.OutsideValue())
    throw std::invalid_argument("incompatible snapshots");
  BlockKeys3 changed;
  before.ForEachBlock([&](Coord3i k, const auto&) {
    if (before.FindBlock(k)!=after.FindBlock(k)) changed.insert(k);
  });
  after.ForEachBlock([&](Coord3i k, const auto&) {
    if (!before.FindBlock(k)) changed.insert(k);
  });
  return changed;
}

template<class Grid>
BlockKeys3 StencilBlocks3(const BlockKeys3& changed, int radius, std::size_t limit) {
  if (radius<0 || radius>32) throw std::invalid_argument("stencil radius outside [0,32]");
  const int pad=(radius+Grid::Side-1)/Grid::Side;
  BlockKeys3 keys;
  for (auto k : changed) {
    Grid::Origin(k);
    for (int i=-pad; i<=pad; ++i)
      for (int j=-pad; j<=pad; ++j)
        for (int l=-pad; l<=pad; ++l) {
          keys.insert({ShiftGridKey(k[0],i),ShiftGridKey(k[1],j),ShiftGridKey(k[2],l)});
          if (keys.size()>limit) throw std::length_error("stencil block limit exceeded");
        }
  }
  return keys;
}

// The output is the previous result of the same background-preserving operation.
template<class Grid, class Op>
BlockKeys3 UpdateStencil3(Grid& output, const Grid& input, const BlockKeys3& changed,
                          int radius, Op op, std::size_t maxBlocks=1048576) {
  using T = typename Grid::Value;
  using Layout=BlockLayout3<Grid::Side>;
  if (output.Spacing()!=input.Spacing() || output.OutsideValue()!=input.OutsideValue())
    throw std::invalid_argument("incompatible stencil output");
  const auto keys=StencilBlocks3<Grid>(changed,radius,maxBlocks);
  if (keys.empty()) return keys;
  Grid next=output;
  auto block=std::make_unique<typename Grid::Block>();
  auto halo=std::make_unique<typename Grid::Halo>();
  for (auto key : keys) {
    const auto start=Grid::Origin(key);
    if (radius<=1) input.ReadHalo(key,*halo);
    for (int i=0; i<Layout::Cells; ++i) {
      const int x=i/Layout::Plane, y=i/Layout::Side%Layout::Side, z=i%Layout::Side;
      const auto read=[&](int dx,int dy,int dz) -> T {
        if (dx < -radius || dx > radius || dy < -radius || dy > radius ||
            dz < -radius || dz > radius) throw std::out_of_range("stencil offset");
        if (radius<=1) return (*halo)[Layout::HaloOffset(x+dx,y+dy,z+dz)];
        return input.Sample({detail::LatticeIndex(double(start[0])+x+dx),
                             detail::LatticeIndex(double(start[1])+y+dy),
                             detail::LatticeIndex(double(start[2])+z+dz)});
      };
      (*block)[i]=op(read);
    }
    next.SetBlock(key,*block);
  }
  output=std::move(next);
  return keys;
}

template<class Grid, class Op>
Grid ApplyStencil3(const Grid& input, int radius, Op op, std::size_t maxBlocks=1048576) {
  Grid result(input.OutsideValue(),input.Spacing());
  const auto keys=ChangedBlocks3(result,input);
  UpdateStencil3(result,input,keys,radius,op,maxBlocks);
  return result;
}

enum class GridFilter3 { Gaussian, Median, Bilateral };

// Spatial sigma is in cells. Range sigma is in field units.
template<class Grid>
BlockKeys3 UpdateFilterGrid3(Grid& output, const Grid& input, const BlockKeys3& changed,
                             GridFilter3 method, int radius=1, double sigma=1,
                             double range=1, std::size_t maxBlocks=1048576) {
  using T=typename Grid::Value;
  static_assert(std::is_floating_point_v<T>);
  if (radius<0 || radius>32 || !(sigma>0 && std::isfinite(sigma)) ||
      !(range>0 && std::isfinite(range))) throw std::invalid_argument("invalid filter parameters");
  std::vector<T> window;
  std::vector<double> weights;
  for (int i=-radius;i<=radius;++i) {
    const double t=i/sigma;
    weights.push_back(std::exp(-0.5*t*t));
  }
  return UpdateStencil3(output,input,changed,radius,[&](const auto& read) -> T {
    const double center=read(0,0,0);
    double delta=0,total=0;
    window.clear();
    for (int i=-radius;i<=radius;++i)
      for (int j=-radius;j<=radius;++j)
        for (int k=-radius;k<=radius;++k) {
          const T v=read(i,j,k);
          if (method==GridFilter3::Median) {window.push_back(v); continue;}
          double w=weights[i+radius]*weights[j+radius]*weights[k+radius];
          if (method==GridFilter3::Bilateral) {
            const double d=(double(v)-center)/range;
            w*=std::exp(-0.5*d*d);
          }
          delta+=w*(double(v)-center);
          total+=w;
        }
    if (method!=GridFilter3::Median) return static_cast<T>(center+delta/total);
    auto middle=window.begin()+window.size()/2;
    std::nth_element(window.begin(),middle,window.end());
    return *middle;
  },maxBlocks);
}

template<class Grid>
Grid FilterGrid3(const Grid& input, GridFilter3 method, int radius=1, double sigma=1,
                 double range=1, std::size_t maxBlocks=1048576) {
  Grid result(input.OutsideValue(),input.Spacing());
  const auto changed=ChangedBlocks3(result,input);
  UpdateFilterGrid3(result,input,changed,method,radius,sigma,range,maxBlocks);
  return result;
}

}  // namespace veng
