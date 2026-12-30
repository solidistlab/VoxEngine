#pragma once

#include <memory>
#include "voxengine/tree/data/nary_tree.h"

namespace veng {

/// Owns an independent root. Writers detach shared payloads before editing.
/// Synchronize capture and reads with writers.
template <typename Tree>
class TreeReadView {
 public:
  using Block = typename Tree::Block;
  using Node = typename Tree::Node;

  explicit TreeReadView(const Tree& source) : tree_(source.ForkAppendOnly()) {}
  NodeHandle GetRoot() const noexcept { return tree_->GetRoot(); }
  uint32_t GetDepth() const noexcept { return tree_->GetDepth(); }
  const Block* GetLeafBlock(NodeHandle handle) const {
    return tree_->GetLeafBlock(handle);
  }
  const Node* LookupNode(NodeHandle handle) const {
    return tree_->LookupNode(handle);
  }
  const Tree& GetTree() const noexcept { return *tree_; }
  std::shared_ptr<Tree> ForkMutable() const { return tree_->ForkAppendOnly(); }
  bool SharesStorageWith(const TreeReadView& other) const noexcept {
    return tree_->SharesStorageWith(*other.tree_);
  }

 private:
  std::shared_ptr<const Tree> tree_;
};

}  // namespace veng
