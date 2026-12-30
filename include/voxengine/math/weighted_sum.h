#pragma once
#include <array>
#include <cstddef>


namespace veng {
// Accumulate in order. The caller normalizes the result.
template<class Scalar,std::size_t Components>
struct WeightedFieldSum {
  Scalar weightSum{};
  std::array<Scalar,Components> weighted{};
  void Add(const std::array<Scalar,Components>& value,Scalar weight) {
    weightSum=weightSum+weight;
    for(std::size_t c=0;c<Components;++c) weighted[c]=weighted[c]+value[c]*weight;
  }
};

}  // namespace veng
