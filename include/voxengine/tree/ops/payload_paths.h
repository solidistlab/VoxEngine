#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>

namespace veng {
// Value-initialize each prefix and preserve child order.
template<std::size_t N, class Payload>
struct PayloadPaths : Payload {
  static_assert(N >= 2);
  static constexpr std::size_t Arity = N;
  std::array<std::unique_ptr<PayloadPaths>,N> children{};
  PayloadPaths& EnsureChild(uint32_t child) {
    if(child>=N) throw std::out_of_range("path child out of range");
    if(!children[child]) children[child]=std::make_unique<PayloadPaths>();
    return *children[child];
  }
  bool HasPaths() const noexcept { return true; }
};

// Build in child order, then visit the parent. The caller fills empty prefixes.
// Paths select individual occurrences, so a handle alone cannot key the cache.
template<class Paths,class Empty,class Leaf,class Node>
auto BuildPathTree(const Paths* paths,uint32_t height,Empty empty,Leaf leaf,Node node) {
  using Result=decltype(empty(height));
  const auto visit=[&](auto&& self,const Paths* at,uint32_t remaining)->Result {
    if(!at) return empty(remaining);
    if(!remaining) return leaf(*at);
    std::array<Result,Paths::Arity> children{};
    for(uint32_t c=0;c<Paths::Arity;++c) children[c]=self(self,at->children[c].get(),remaining-1u);
    return node(children,remaining);
  };
  return visit(visit,paths,height);
}
} // namespace veng
