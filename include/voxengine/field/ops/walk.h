#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <stdexcept>

namespace veng {
template<std::size_t Dim> struct SweepOrdering {
  uint32_t mask;
  std::array<bool,Dim> reverse;
  uint32_t Directed(uint32_t value,std::size_t axis) const noexcept {return reverse[axis] ? mask-value : value;}
  template<class Coordinate> uint64_t Rank(const Coordinate& coordinate) const noexcept {
    uint64_t wave=0;
    for(std::size_t axis=0;axis<Dim;++axis) wave+=Directed(coordinate[axis],axis);
    return wave;
  }
  template<class Coordinate> bool Less(const Coordinate& a,const Coordinate& b) const noexcept {
    const auto aw=Rank(a),bw=Rank(b);
    if(aw!=bw) return aw<bw;
    for(std::size_t axis=0;axis<Dim;++axis) {
      const auto av=Directed(a[axis],axis),bv=Directed(b[axis],axis);
      if(av!=bv) return av<bv;
    }
    return false;
  }
};
namespace sweep_detail {
template<std::size_t Position,std::size_t Dim,int Side,class Visit>
void Grid(const std::array<bool,Dim>& reverse,const std::array<std::size_t,Dim>& order,
          std::array<int32_t,Dim>& coordinate,Visit& visit) {
  if constexpr(Position==Dim) visit(coordinate);
  else {
    const auto axis=order[Position];
    for(int32_t index=0;index<Side;++index) {
      coordinate[axis]=reverse[axis] ? Side-1-index : index;
      Grid<Position+1,Dim,Side>(reverse,order,coordinate,visit);
    }
  }
}
}
template<std::size_t Dim> constexpr auto NaturalAxisOrder() {
  std::array<std::size_t,Dim> order{};
  for(std::size_t i=0;i<Dim;++i) order[i]=i;
  return order;
}
// Last axis fastest. Later cells see earlier writes.
template<std::size_t Dim,int Side,class Visit>
void ForEachSweepCell(const std::array<bool,Dim>& reverse,Visit visit,
    const std::array<std::size_t,Dim>& order=NaturalAxisOrder<Dim>()) {
  static_assert(Dim>0 && Side>0,"empty sweep grid");
  std::array<bool,Dim> seen{};
  for(auto axis:order) {
    if(axis>=Dim || seen[axis]) throw std::invalid_argument("invalid sweep axis order");
    seen[axis]=true;
  }
  std::array<int32_t,Dim> coordinate{};
  sweep_detail::Grid<0,Dim,Side>(reverse,order,coordinate,visit);
}

}  // namespace veng
