#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <type_traits>
#include <vector>

#include "voxengine/field/ops/stencil.h"

namespace veng {

enum class Morphology { Dilate, Erode, Open, Close };

// Binary masks, Euclidean ball in lattice units, zero exterior.
template<class Grid>
Grid MorphMask3(const Grid& input, Morphology method, int radius=1,
                std::size_t maxBlocks=1048576) {
  using T=typename Grid::Value;
  static_assert(std::is_integral_v<T>);
  if (input.OutsideValue()!=0 || radius<0 || radius>32)
    throw std::invalid_argument("invalid binary morphology parameters");
  const auto pass=[&](const Grid& field,bool grow) {
    return ApplyStencil3(field,radius,[&](const auto& read) -> T {
      if ((read(0,0,0)!=0)==grow) return T(grow);
      for (int x=-radius;x<=radius;++x)
        for (int y=-radius;y<=radius;++y)
          for (int z=-radius;z<=radius;++z)
            if (x*x+y*y+z*z<=radius*radius && (read(x,y,z)!=0)==grow) return T(grow);
      return T(!grow);
    },maxBlocks);
  };
  if (method==Morphology::Open) return pass(pass(input,false),true);
  if (method==Morphology::Close) return pass(pass(input,true),false);
  return pass(input,method==Morphology::Dilate);
}

// Flood the six-connected exterior from all faces of an inclusive box.
template<class Grid>
Grid FillHoles3(const Grid& input, Coord3i lo, Coord3i hi,
                std::size_t maxCells=16u*1024u*1024u) {
  static_assert(std::is_integral_v<typename Grid::Value>);
  if (input.OutsideValue()!=0) throw std::invalid_argument("expected zero exterior");
  std::array<std::size_t,3> size{},stride{};
  std::size_t count=1;
  for (int d=2;d>=0;--d) {
    if (hi[d]<lo[d]) throw std::invalid_argument("empty fill bounds");
    const uint64_t length=uint64_t(int64_t(hi[d])-lo[d])+1;
    if (length>maxCells/count) throw std::length_error("fill volume limit exceeded");
    size[d]=static_cast<std::size_t>(length);
    stride[d]=count;
    count*=size[d];
  }
  const auto point=[&](std::size_t i) {
    Coord3i p{};
    for (int d=0;d<3;++d) p[d]=int32_t(int64_t(lo[d])+int64_t(i/stride[d]%size[d]));
    return p;
  };
  std::vector<uint8_t> seen(count);
  std::vector<std::size_t> queue;
  const auto push=[&](std::size_t i) {
    if (!seen[i]) {seen[i]=1; queue.push_back(i);}
  };
  for (std::size_t i=0;i<count;++i) {
    const auto p=point(i);
    if (input.Sample(p)!=0) seen[i]=1;
    else for (int d=0;d<3;++d) if (p[d]==lo[d] || p[d]==hi[d]) {push(i); break;}
  }
  for (std::size_t j=0;j<queue.size();++j) {
    const auto i=queue[j];
    for (int d=0;d<3;++d) {
      const auto c=i/stride[d]%size[d];
      if (c) push(i-stride[d]);
      if (c+1<size[d]) push(i+stride[d]);
    }
  }
  auto result=input;
  for (std::size_t i=0;i<count;++i) if (!seen[i]) result.Set(point(i),1);
  return result;
}

}  // namespace veng
