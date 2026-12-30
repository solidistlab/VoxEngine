#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <stdexcept>

namespace veng {
// Input must be sorted by stable rank. The callback synchronizes each group.
template<class Size,class Rank,class Group>
void ForEachWavefrontGroup(Size count,Rank rank,Group group) {
  Size begin=0;
  while(begin<count) {
    Size end=begin+1;
    while(end<count && rank(end)==rank(begin)) ++end;
    group(begin,end);begin=end;
  }
}

}  // namespace veng
