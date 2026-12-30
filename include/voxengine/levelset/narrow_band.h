#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <stdexcept>
#include <type_traits>
#include <vector>

#include "voxengine/core/coord_types.h"

namespace veng {

// Only the open band has scalar blocks. Deep negative samples use Z intervals.
template<class Grid>
class NarrowBand3 {
 public:
  using Value=typename Grid::Value;
  using Coordinate=Coord3i;
  static constexpr unsigned Dim=3;
  static_assert(std::is_floating_point_v<Value>);
  NarrowBand3(const Grid& input, Value width) : band_(width,input.Spacing()) {
    if (!(width>0 && width<=input.OutsideValue()))
      throw std::invalid_argument("band exceeds positive exterior");
    // Consume blocks in lexicographic order, so each column advances in Z.
    input.ForEachActive([&](Coord3i p,Value v) {
      if (v<=-width) {
        auto& runs=interior_[{p[0],p[1]}];
        if (!runs.empty() && int64_t(runs.back()[1])+1==p[2]) runs.back()[1]=p[2];
        else {runs.push_back({p[2],p[2]}); ++runCount_;}
      } else if (v<width) band_.Set(p,v);
    });
  }
  Value Sample(Coord3i p) const {
    const auto v=band_.Sample(p);
    if (v!=OutsideValue()) return v;
    const auto it=interior_.find({p[0],p[1]});
    if (it!=interior_.end()) {
      const auto& runs=it->second;
      const auto hit=std::lower_bound(runs.begin(),runs.end(),p[2],
          [](const auto& run,int32_t z){return run[1]<z;});
      if (hit!=runs.end() && (*hit)[0]<=p[2]) return -OutsideValue();
    }
    return OutsideValue();
  }
  Value OutsideValue() const {return band_.OutsideValue();}
  double Spacing() const {return band_.Spacing();}
  auto GetMetric() const {return band_.GetMetric();}
  std::size_t BandSamples() const {return band_.ActiveCount();}
  std::size_t BandBlocks() const {return band_.BlockCount();}
  std::size_t InteriorRuns() const {return runCount_;}
  Grid Expand(std::size_t maxSamples=256u*1024u*1024u) const {
    if (band_.ActiveCount()>maxSamples) throw std::length_error("band expansion limit");
    maxSamples-=band_.ActiveCount();
    Grid result=band_;
    for (const auto& column : interior_)
      for (const auto& run : column.second) {
        const auto n=uint64_t(int64_t(run[1])-run[0])+1;
        if (n>maxSamples) throw std::length_error("interior expansion limit");
        maxSamples-=static_cast<std::size_t>(n);
        for (int64_t z=run[0];z<=run[1];++z)
          result.Set({column.first[0],column.first[1],int32_t(z)},-OutsideValue());
      }
    return result;
  }
 private:
  Grid band_;
  std::map<std::array<int32_t,2>, std::vector<std::array<int32_t,2>>> interior_;
  std::size_t runCount_=0;
};

}  // namespace veng
