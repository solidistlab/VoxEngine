#pragma once
#include <array>
#include <cstddef>


namespace veng {

struct IgnoreFieldDependency {
  template<class Coordinate, class Edge>
  void operator()(const Coordinate&, const Edge&, std::size_t) const noexcept {}
};
enum class FieldDependencyMode { Keep, Copy, Combine };
template<class Coordinate,class Weight,std::size_t Capacity>
struct FieldDependencies {
  struct Entry {Coordinate coordinate{};Weight weight{};};
  FieldDependencyMode mode=FieldDependencyMode::Keep;
  std::array<Entry,Capacity> entries{};
  std::size_t count=0;
};
// Use enter to check bounds and break cycles. Rejected samples are still read.
// Supply boundary values. The before callback runs on each edge before descent.
template<class Coordinate,class Enter,class Dependencies,class Read,class Write,
         class Begin,class Consume,class Finish,class BeforeDependency=IgnoreFieldDependency>
void ResolveFieldDependencies(const Coordinate& coordinate,Enter enter,
    Dependencies dependencies,Read read,Write write,Begin begin,
    Consume consume,Finish finish,BeforeDependency before={}) {
  auto resolve=[&](auto&& self,const Coordinate& at)->void {
    if(!enter(at)) return;
    const auto edges=dependencies(at);
    if(edges.mode==FieldDependencyMode::Keep) return;
    if(edges.mode==FieldDependencyMode::Copy) {
      before(at,edges.entries[0],std::size_t{0});
      const auto& next=edges.entries[0].coordinate;
      self(self,next);
      write(at,read(next));
      return;
    }
    auto accumulator=begin();
    for(std::size_t i=0;i<edges.count;++i) {
      const auto& edge=edges.entries[i];
      before(at,edge,i);
      self(self,edge.coordinate);
      consume(accumulator,read(edge.coordinate),edge.weight);
    }
    write(at,finish(accumulator));
  };
  resolve(resolve,coordinate);
}

}  // namespace veng
