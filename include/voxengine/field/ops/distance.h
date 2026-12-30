#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <vector>

namespace veng {

// Euclidean distance to the nearest nonzero sample. The last axis is contiguous.
// Each line is the lower envelope of equally curved parabolas.
template<std::size_t Dim, class Mask>
std::vector<double> EuclideanDistance(const Mask& seeds, std::array<std::size_t,Dim> shape,
                                      std::array<double,Dim> spacing,
                                      std::size_t maxCells=64u*1024u*1024u) {
  static_assert(Dim==2 || Dim==3);
  std::size_t count=1;
  for (std::size_t axis=0;axis<Dim;++axis) {
    const double h=spacing[axis];
    if (!shape[axis] || !(h>0 && std::isnormal(h*h)))
      throw std::invalid_argument("invalid distance grid");
    if (shape[axis]>maxCells/count) throw std::length_error("distance grid too large");
    const double extent=h*double(shape[axis]);
    if (!(extent*extent<(std::numeric_limits<double>::max)()/Dim))
      throw std::overflow_error("distance extent overflow");
    count*=shape[axis];
  }
  if (seeds.size()!=count) throw std::invalid_argument("wrong seed count");
  constexpr double inf=std::numeric_limits<double>::infinity();
  std::vector<double> result(count,inf);
  for (std::size_t i=0;i<count;++i) if (seeds[i]) result[i]=0;
  std::size_t stride=1;
  for (std::size_t axis=Dim;axis-- > 0;) {
    const auto n=shape[axis];
    const double scale=spacing[axis]*spacing[axis];
    std::vector<std::size_t> sites(n);
    std::vector<double> starts(n),base(n);
    for (std::size_t slab=0;slab<count;slab+=stride*n)
      for (std::size_t offset=0;offset<stride;++offset) {
        const auto index=[&](std::size_t i) {return slab+offset+i*stride;};
        std::size_t used=0;
        for (std::size_t i=0;i<n;++i) {
          const double value=result[index(i)];
          if (!std::isfinite(value)) continue;
          double cut=-inf;
          while (used) {
            const auto j=sites[used-1];
            cut=0.5*(double(i)+double(j))+
                (value-base[used-1])/(2*scale*double(i-j));
            if (cut>starts[used-1]) break;
            --used;
          }
          starts[used]=used ? cut : -inf;
          sites[used]=i;
          base[used++]=value;
        }
        if (!used) continue;
        std::size_t k=0;
        for (std::size_t i=0;i<n;++i) {
          while (k+1<used && starts[k+1]<=double(i)) ++k;
          const double delta=double(i)-double(sites[k]);
          result[index(i)]=base[k]+scale*delta*delta;
        }
      }
    stride*=n;
  }
  for (double& x : result) x=std::sqrt(x);
  return result;
}

}  // namespace veng
