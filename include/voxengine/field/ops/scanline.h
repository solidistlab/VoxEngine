#pragma once

#include <algorithm>
#include <cstddef>
#include <stdexcept>
#include <vector>

namespace veng {

// Runs are compared to their first sample. Store exclusive ends per position.
template<class Line, class Equal>
std::vector<std::size_t> ScanlineRunEnds(const Line& values, Equal equal) {
  std::vector<std::size_t> ends(values.size());
  for (std::size_t first=0; first<values.size();) {
    std::size_t end=first+1;
    while (end<values.size() && equal(values[end], values[first])) ++end;
    for (auto i=first; i<end; ++i) ends[i]=end;
    first=end;
  }
  return ends;
}

// Integrate a piecewise constant signal over [begin,end) in source order.
template<class T, class Weight, class Read>
T ConvolveRuns(const std::vector<std::size_t>& ends, std::size_t begin,
               std::size_t end, Weight weight, Read read) {
  if (begin>end || end>ends.size()) throw std::out_of_range("invalid scanline window");
  T sum{};
  for (auto pos=begin; pos<end;) {
    const auto next=(std::min)(end,ends[pos]);
    if (next<=pos) throw std::invalid_argument("invalid scanline run");
    const T w=weight(pos,next);
    sum=sum+w*read(pos);
    pos=next;
  }
  return sum;
}

}  // namespace veng
