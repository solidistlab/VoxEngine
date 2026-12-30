#include "voxengine/tree/ops/uniform_subtree.h"
#include <array>
#include <iostream>
#include <memory>
#include <stdexcept>
namespace {
struct Node {
  std::array<std::shared_ptr<Node>,8> children{};
  unsigned height=0;
  Node() {++live;}
  ~Node() {--live;}
  static unsigned live;
};
unsigned Node::live=0;
}
int main() {
  try {
    for(unsigned height:{0u,1u,8u,32u}) {
      unsigned leaves=0,parents=0;
      std::weak_ptr<Node> lastLeaf;
      {
        auto root=veng::BuildUniformChain(height,[&] {++leaves;auto p=std::make_shared<Node>();lastLeaf=p;return p;},
            [&](const auto& child,uint32_t level) {
              if(level!=++parents || child->height+1!=level) throw std::runtime_error("parent order/height");
              auto p=std::make_shared<Node>();p->children.fill(child);p->height=level;return p;
            });
        if(leaves!=1 || parents!=height || root->height!=height || Node::live!=height+1) return 1;
        auto node=root;
        for(unsigned level=height;level;--level) {
          for(auto& child:node->children) if(child!=node->children[0]) return 1;
          node=node->children[0];
        }
      }
      if(Node::live || !lastLeaf.expired()) throw std::runtime_error("owning handle retained after chain destruction");
    }
    try {
      veng::BuildUniformChain(4,[] {return std::make_shared<Node>();},[](const auto&,uint32_t)->std::shared_ptr<Node> {throw std::runtime_error("builder failed");});
      return 1;
    }catch(const std::runtime_error&) {}
    if(Node::live) return 1;
    std::cout<<"uniform chain: ordered heights, shared children, owning lifetime and exception cleanup passed\n";
  }catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
}
