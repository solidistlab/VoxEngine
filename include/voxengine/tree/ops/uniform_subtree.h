#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <utility>

#include "voxengine/tree/data/node_handle.h"

namespace veng {

// Build from a height-zero leaf. Each parent replicates one retained child.
template<class MakeLeaf,class MakeParent>
auto BuildUniformChain(uint32_t height,MakeLeaf makeLeaf,MakeParent parent) {
  auto child=makeLeaf();
  for(uint32_t level=0;level<height;++level) child=parent(child,level+1u);
  return child;
}

// Check the cache before the terminal test. Publish on return.
// Keys must eventually reach a terminal.
template <class Handle, class Key, class Find, class Terminal, class Descend,
          class Leaf, class Parent, class Store>
Handle ResolveUniformSubtree(const Key& key, Find find, Terminal terminal,
                             Descend descend, Leaf leaf, Parent parent,
                             Store store) {
  if (auto cached = find(key)) return *cached;
  Handle result;
  if (terminal(key))
    result = leaf(key);
  else
    result = parent(
        key, ResolveUniformSubtree<Handle>(descend(key), find, terminal,
                                           descend, leaf, parent, store));
  store(key, result);
  return result;
}

struct IgnoreUniformBuild {
  template<class Key> void operator()(NodeHandle,uint32_t,const Key&) const noexcept {}
};

struct DefaultUniformNodeMetadata {
  template <typename Node, typename Tree>
  void operator()(Node&, const Tree&) const {}
};

/// Keep the arena alive and append only. Ordered keys must cover all leaf data
/// and metadata. Use stable, position-independent policies and synchronize
/// writers externally. Failures preserve cached lower levels. The caller publishes roots.
template <typename Tree, typename Key, typename MakeLeaf,
          typename FinalizeNode = DefaultUniformNodeMetadata, typename AfterBuild = IgnoreUniformBuild>
class UniformSubtreeBuilder {
 public:
  UniformSubtreeBuilder(Tree& tree, MakeLeaf makeLeaf, FinalizeNode finalize = {}, AfterBuild afterBuild = {})
      : tree_(tree), makeLeaf_(std::move(makeLeaf)), finalize_(std::move(finalize)), afterBuild_(std::move(afterBuild)) {}
  UniformSubtreeBuilder(const UniformSubtreeBuilder&) = delete;
  UniformSubtreeBuilder& operator=(const UniformSubtreeBuilder&) = delete;

  NodeHandle Get(uint32_t height, const Key& key) {
    const auto known = memo_.find({height, key});
    if (known != memo_.end()) return known->second;
    // Build bottom-up to avoid recursion on deep chains.
    NodeHandle child = NodeHandle::Invalid();
    for (uint32_t level = 0;; ++level) {
      const auto cacheKey = std::make_pair(level, key);
      const auto found = memo_.find(cacheKey);
      if (found != memo_.end()) {
        child = found->second;
      } else {
        if (level == 0) {
          child = tree_.CreateLeaf(makeLeaf_(key));
        } else {
          typename Tree::Node node;
          for (uint32_t index = 0; index < Tree::N; ++index) node.SetChild(index, child);
          finalize_(node, tree_);
          child = tree_.BuildInternal(node);
        }
        afterBuild_(child,level,key);
        memo_.emplace(cacheKey, child);
      }
      if (level == height) return child;
    }
  }

  std::size_t CachedSubtreeCount() const noexcept { return memo_.size(); }

 private:
  Tree& tree_;
  MakeLeaf makeLeaf_;
  FinalizeNode finalize_;
  AfterBuild afterBuild_;
  std::map<std::pair<uint32_t, Key>, NodeHandle> memo_;
};

template <typename Key, typename Tree, typename MakeLeaf,
          typename FinalizeNode = DefaultUniformNodeMetadata, typename AfterBuild = IgnoreUniformBuild>
auto MakeUniformSubtreeBuilder(Tree& tree, MakeLeaf makeLeaf, FinalizeNode finalize = {}, AfterBuild afterBuild = {}) {
  return UniformSubtreeBuilder<Tree, Key, MakeLeaf, FinalizeNode, AfterBuild>(
      tree, std::move(makeLeaf), std::move(finalize), std::move(afterBuild));
}

}  // namespace veng
