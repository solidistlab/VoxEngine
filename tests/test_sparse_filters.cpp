#include "sparse_check.hpp"
#include "voxengine/field/ops/morphology.h"
#include "voxengine/field/ops/pyramid.h"
#include "voxengine/field/ops/scanline.h"

int main() {
  using namespace veng;
  Grid f(0,0.25);
  for (int i=0;i<8;++i) f.Set({-2+i/4,2+i/2%2,4+i%2},float(i+1));
  f.Set({1000000000,0,0},8);
  const auto pyramid=GridPyramid3(f,4);
  Check(pyramid.size()==4 && pyramid.back().Spacing()==2,"pyramid levels");
  Check(pyramid[1].Sample({-1,1,2})==4.5 && pyramid[1].Sample({500000000,0,0})==1,"parents");
  for (const auto& g : pyramid) {
    double total=0;
    g.ForEachActive([&](P,float x){total+=x;});
    Check(g.BlockCount()==2 && total*std::pow(g.Spacing(),3)==44.0/64,"volume integral");
  }
  Reject<std::invalid_argument>([&]{GridPyramid3(f,0);});
  SparseGrid3<double> decimal(0.1);
  decimal.Set({-7,23,-15},0.5);
  auto parent=CoarsenGrid3(decimal,CellAverage3{});
  Check(parent.OutsideValue()==0.1 && parent.ActiveCount()==1,"stable coarse exterior");
  Check(std::abs(parent.Sample({-4,11,-8})-0.15)<1e-12,"negative parent");
  int regions=0;
  int64_t volume=0;
  VisitCoarseningTiles3({-7,-5,-7},{134,135,140},8,8,
      [&](P lo,P hi,P first,P last) {
        int64_t size=1;
        for (int d=0;d<3;++d) {
          Check(hi[d]>=lo[d] && hi[d]-lo[d]<128,"tile size");
          Check(first[d]%8==0 && last[d]%8==0 && lo[d]>=2*first[d] &&
                hi[d]<2*last[d]+16,"tile alignment");
          size*=hi[d]-lo[d]+1;
        }
        ++regions;
        volume+=size;
      });
  Check(regions==8 && volume==142*141*148,"clipped partition");
  const auto oct=ReduceOctet3(-1,0,1,[](int64_t x,int64_t y,int64_t z){return x*100+y*10+z;},
                              [](const auto& values){return values;});
  Check(oct[0]==-198 && oct[1]==-197 && oct[4]==-98 && oct[7]==-87,"octet order");
  const std::vector<float> line{1,1,1,3,3,2};
  const auto runs=ScanlineRunEnds(line,[](float a,float b){return a==b;});
  Check(ConvolveRuns<float>(runs,1,5,[](auto i,auto j){return float(j-i);},
      [&](auto i){return line[i];})==8,"partial runs");

  using Mask=SparseGrid3<uint8_t>;
  Mask mask;
  mask.Set({-1,7,8},3);
  auto ball=MorphMask3(mask,Morphology::Dilate);
  Check(ball.ActiveCount()==7 && ball.Sample({0,7,8})==1,"cross-block dilation");
  Check(MorphMask3(ball,Morphology::Erode).ActiveCount()==1,"erosion");
  Check(MorphMask3(mask,Morphology::Open).ActiveCount()==0,"opening");
  auto shell=ball;
  shell.Set({-1,7,8},0);
  Check(MorphMask3(shell,Morphology::Close).Sample({-1,7,8})==1,"closing");
  Check(FillHoles3(shell,{-4,4,5},{2,10,11}).ActiveCount()==7,"interior fill");
  shell.Set({0,7,8},0);
  Check(FillHoles3(shell,{-4,4,5},{2,10,11}).ActiveCount()==5,"open channel");
  Reject<std::length_error>([&]{FillHoles3(shell,{-4,4,5},{2,10,11},50);});

  Grid impulse;
  impulse.Set({7,0,0},1);
  const auto smooth=FilterGrid3(impulse,GridFilter3::Gaussian);
  double sum=0;
  smooth.ForEachActive([&](P,float v){sum+=v;});
  Check(std::abs(sum-1)<1e-6 && smooth.Sample({8,0,0})>0,"Gaussian across block");
  Check(!FilterGrid3(impulse,GridFilter3::Median).ActiveCount(),"median");
  Check(FilterGrid3(impulse,GridFilter3::Bilateral,1,1,0.01).Sample({7,0,0})>0.99,"bilateral");
  auto op=[](const auto& read){return read(-1,0,0)+read(1,0,0);};
  impulse.Set({-3000,0,0},4);
  auto old=impulse;
  auto result=ApplyStencil3(impulse,1,op);
  const auto* far=result.FindBlock(Grid::Key({-2999,0,0}));
  impulse.Set({7,0,0},0);
  impulse.Set({8,0,0},2);
  const auto changed=ChangedBlocks3(old,impulse);
  Check(changed.size()==2,"added and removed blocks");
  const auto touched=UpdateStencil3(result,impulse,changed,1,op);
  auto entire=ApplyStencil3(impulse,1,op);
  Check(touched.size()==36 && far && far==result.FindBlock(Grid::Key({-2999,0,0})),"local update");
  Check(result.ActiveCount()==entire.ActiveCount(),"incremental count");
  entire.ForEachActive([&](P p,float v){Check(result.Sample(p)==v,"incremental values");});
  Reject<std::length_error>([&]{UpdateStencil3(result,impulse,changed,1,op,1);});
}
