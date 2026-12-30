#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
namespace veng {
enum class QueryStep { Prune, Hit, Descend };
struct AcceptQueryChild {
  template<class Minimum,class Edge> bool operator()(const Minimum&,Edge) const {return true;}
};
// Query each occurrence separately. Descend only above leaf height.
// First axis uses the high child bit, last axis varies fastest.
template<std::size_t Dim,class Context,class Scalar,class Order,class Visit,
         class Descend,class AcceptChild=AcceptQueryChild>
bool QuerySpatialTree(const Context& root,const std::array<Scalar,Dim>& minimum,
    Scalar edge,uint32_t levels,const Order& order,Visit visit,Descend descend,
    AcceptChild acceptChild={}) {
  static_assert(Dim > 0 && Dim < 32, "unsupported spatial dimension");
  auto recurse=[&](auto&& self,const Context& context,
      const std::array<Scalar,Dim>& lo,Scalar width,uint32_t remaining,uint32_t depth)->bool {
    const auto step=visit(context,lo,width,remaining,depth);
    if(step!=QueryStep::Descend) return step==QueryStep::Hit;
    if(remaining==0) throw std::invalid_argument("spatial query descended below leaf height");
    const Scalar childEdge=width*Scalar(0.5);
    for(const auto child:order) {
      auto childMinimum=lo;
      for(std::size_t axis=0;axis<Dim;++axis)
        childMinimum[axis]+=static_cast<Scalar>((child>>(Dim-1-axis))&1u)*childEdge;
      if(!acceptChild(childMinimum,childEdge)) continue;
      const Context next=descend(context,child);
      if(self(self,next,childMinimum,childEdge,remaining-1,depth+1)) return true;
    }
    return false;
  };
  return recurse(recurse,root,minimum,edge,levels,0u);
}
} // namespace veng
