#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <algorithm>
#include <functional>
#include <limits>
#include <map>
#include <utility>
#include <vector>

#include "voxengine/core/union_find.h"

namespace veng {
// Visit lower neighbors in stride order. Inactive cells get separate labels.
template <std::size_t Side, std::size_t Dim, class Label, class Active>
auto LabelBlockComponents(Active active, const std::array<std::size_t, Dim>& strides) {
  constexpr std::size_t count = [] { std::size_t n=1; for(std::size_t d=0; d<Dim; ++d) n*=Side; return n; }();
  static_assert(count <= std::numeric_limits<Label>::max(), "label range too small");
  std::array<Label, count> parent{}, labels{}, ids{};
  for(std::size_t i=0;i<count;++i) parent[i]=static_cast<Label>(i);
  ids.fill(std::numeric_limits<Label>::max());
  for(std::size_t i=0;i<count;++i) {
    if(!active(i)) continue;
    for(const auto stride:strides)
      if((i/stride)%Side && active(i-stride))
        JoinSetsDirected(parent,static_cast<Label>(i),static_cast<Label>(i-stride));
  }
  Label next=0;
  for(std::size_t i=0;i<count;++i) {
    const auto root=FindSetHalving(parent,static_cast<Label>(i));
    if(ids[root]==std::numeric_limits<Label>::max()) ids[root]=next++;
    labels[i]=ids[root];
  }
  return labels;
}
// Pair the low face with the adjacent block's high face.
template <std::size_t Side, std::size_t Count, class Visit>
void VisitNegativeBlockFace(std::size_t stride, Visit visit) {
  for(std::size_t i=0;i<Count;++i)
    if((i/stride)%Side==0) visit(i,i+(Side-1)*stride);
}

}  // namespace veng
