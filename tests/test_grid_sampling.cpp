#include "voxengine/field/ops/sample.h"
#include <iostream>
#include <stdexcept>
void Check(bool b) {if(!b)throw std::runtime_error("grid sampling contract");}
int main() {
  for(int x=-5;x<5;++x) for(int y=-5;y<5;++y) {
    const std::array<double,2> point{x+0.125,y+0.75};
    const auto location=veng::LocateGridSample(point,0.5);
    double weightSum=0,interpolated=0;
    unsigned count=0;
    veng::ForEachMultilinearCorner(location,[&](const auto& at,double weight){
      weightSum+=weight;interpolated+=weight*(2*(at[0]+0.5)+4*(at[1]+0.5)+8);++count;
    });
    Check(count==4 && weightSum==1 && interpolated==2*point[0]+4*point[1]+8);
  }
  const std::array<double,3> fraction{0.25,0.5,0.75};
  std::array<double,8> samples{};
  for(unsigned c=0;c<8;++c)samples[c]=double((c>>2)*2+((c>>1)&1)*4+(c&1)*8+16);
  Check(veng::InterpolateTrilinear(samples,fraction)==24.5);
  std::cout<<"100 negative/positive 2D affine resamples and ordered 3D interpolation passed\n";
}
