#include "voxengine/tree/ops/payload_paths.h"
#include <iostream>
#include <stdexcept>
#include <vector>
struct Payload {unsigned value=0;};
int main() {
  try {
    using Paths=veng::PayloadPaths<4,Payload>;Paths paths;
    paths.EnsureChild(2).EnsureChild(1).value=7;
    paths.EnsureChild(0).EnsureChild(3).value=9;
    std::vector<unsigned> order;
    const auto result=veng::BuildPathTree(&paths,2,
        [](uint32_t height) {return height ? 100u:0u;},
        [&](const Paths& p) {order.push_back(p.value);return p.value;},
        [](const auto& values,uint32_t) {unsigned sum=0;for(auto v:values) sum+=v;return sum;});
    if(result!=216 || order!=std::vector<unsigned>{9,7}) throw std::runtime_error("path order/empty subtree height");
    try {paths.EnsureChild(4);return 1;}catch(const std::out_of_range&) {}
    if(paths.children[1] || paths.children[3]) throw std::runtime_error("failed path mutated prefixes");
    std::cout<<"payload paths: ordered sparse reconstruction and caller payloads passed\n";
  }catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
}
