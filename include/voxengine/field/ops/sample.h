#pragma once
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
namespace veng {
template<std::size_t Dim,class Scalar> struct GridSampleLocation {
  std::array<int64_t,Dim> base{};
  std::array<Scalar,Dim> fraction{};
};
// Requires a finite input and a lower lattice index that fits in int64.
template<std::size_t Dim,class Scalar>
auto LocateGridSample(const std::array<Scalar,Dim>& point,Scalar centreOffset) {
  GridSampleLocation<Dim,Scalar> location;
  for(std::size_t axis=0;axis<Dim;++axis) {
    location.base[axis]=static_cast<int64_t>(std::floor(point[axis]-centreOffset));
    location.fraction[axis]=point[axis]-(static_cast<Scalar>(location.base[axis])+centreOffset);
  }
  return location;
}
// First axis is the high bit. Emit corners in bit order, multiplying weights by axis.
template<std::size_t Dim,class Scalar,class Visit>
void ForEachMultilinearCorner(const GridSampleLocation<Dim,Scalar>& location,Visit visit) {
  static_assert(Dim>0 && Dim<32,"unsupported interpolation dimension");
  for(uint32_t corner=0;corner<(uint32_t{1}<<Dim);++corner) {
    auto coordinate=location.base;Scalar weight=Scalar(1);
    for(std::size_t axis=0;axis<Dim;++axis) {
      const bool upper=(corner&(uint32_t{1}<<(Dim-1-axis)))!=0;
      if(upper) ++coordinate[axis];
      weight*=upper ? location.fraction[axis] : Scalar(1)-location.fraction[axis];
    }
    visit(coordinate,weight);
  }
}
// Interpolate the last axis first to preserve rounding. First axis is the high bit.
template<class Scalar>
Scalar InterpolateTrilinear(const std::array<Scalar,8>& samples,
                           const std::array<Scalar,3>& fraction) {
  const auto wx=fraction[0],wy=fraction[1],wz=fraction[2];
  const Scalar c00=samples[0]*(Scalar(1)-wz)+samples[1]*wz;
  const Scalar c01=samples[2]*(Scalar(1)-wz)+samples[3]*wz;
  const Scalar c10=samples[4]*(Scalar(1)-wz)+samples[5]*wz;
  const Scalar c11=samples[6]*(Scalar(1)-wz)+samples[7]*wz;
  const Scalar c0=c00*(Scalar(1)-wy)+c01*wy;
  const Scalar c1=c10*(Scalar(1)-wy)+c11*wy;
  return c0*(Scalar(1)-wx)+c1*wx;
}
} // namespace veng
