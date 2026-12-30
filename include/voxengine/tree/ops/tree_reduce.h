#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <algorithm>
#include <unordered_map>
#include <utility>
#include <vector>
#include "voxengine/tree/data/node_handle.h"

namespace veng {
struct NeverStopTreeReduction {
  template<class Result> bool operator()(const Result&) const noexcept {return false;}
};
struct IgnoreTreeReductionResult {
  template<class Result> void operator()(NodeHandle,const Result&) const noexcept {}
};
template<class Result> struct NoTreeReductionShortcut {
  std::optional<Result> operator()(NodeHandle) const noexcept { return std::nullopt; }
};

enum class TreeReduceError {
  InvalidHandle, LeafOutOfRange, InternalOutOfRange, MissingLeaf, MissingInternal, Cycle
};
template <typename Result> struct RejectTreeReduceError {
  Result operator()(TreeReduceError, NodeHandle) const {
    throw std::runtime_error("ordered tree reduction: invalid or missing payload");
  }
};

/// Map each leaf once. Fold from child zero in order, counting every occurrence.
/// Use copyable, default-constructible results and position-independent callbacks.
/// Keep inputs alive and immutable. Failed parents can reuse completed children.
template <typename Tree, typename Result, typename LeafMap, typename Combine,
          typename Error = RejectTreeReduceError<Result>>
class OrderedTreeReducer {
 public:
  OrderedTreeReducer(const Tree& tree, LeafMap leaf, Combine combine, Error error = {})
      : tree_(tree), leaf_(std::move(leaf)), combine_(std::move(combine)), error_(std::move(error)),
        leaves_(tree.leafStorage().Capacity()), leafState_(leaves_.size(), 0),
        nodes_(tree.topology()->NodeStorage().Capacity()), nodeState_(nodes_.size(), 0) {}
  OrderedTreeReducer(const OrderedTreeReducer&) = delete;
  OrderedTreeReducer& operator=(const OrderedTreeReducer&) = delete;

  Result Reduce(NodeHandle handle) {
    if (!handle.IsValid()) return error_(TreeReduceError::InvalidHandle, handle);
    const bool isLeaf = handle.IsLeaf();
    const std::size_t index = handle.GetIndex();
    auto& values = isLeaf ? leaves_ : nodes_;
    auto& state = isLeaf ? leafState_ : nodeState_;
    if (index >= values.size()) return error_(isLeaf ? TreeReduceError::LeafOutOfRange
                                                   : TreeReduceError::InternalOutOfRange, handle);
    if (state[index] == 2) return values[index];
    if (state[index] == 1) return error_(TreeReduceError::Cycle, handle);
    state[index] = 1;
    try {
      if (isLeaf) {
        const auto* block = tree_.GetLeafBlock(handle);
        values[index] = block ? leaf_(*block) : error_(TreeReduceError::MissingLeaf, handle);
      } else {
        const auto* node = tree_.LookupNode(handle);
        if (!node) {
          values[index] = error_(TreeReduceError::MissingInternal, handle);
        } else {
          Result sum = Reduce(node->GetChild(0));
          for (uint32_t child = 1; child < Tree::N; ++child)
            sum = combine_(sum, Reduce(node->GetChild(child)));
          values[index] = std::move(sum);
        }
      }
      state[index] = 2;
      return values[index];
    } catch (...) {
      state[index] = 0;
      throw;
    }
  }

 private:
  const Tree& tree_;
  LeafMap leaf_;
  Combine combine_;
  Error error_;
  std::vector<Result> leaves_;
  std::vector<uint8_t> leafState_;
  std::vector<Result> nodes_;
  std::vector<uint8_t> nodeState_;
};

template <typename Result, typename Tree, typename LeafMap, typename Combine,
          typename Error = RejectTreeReduceError<Result>>
auto MakeOrderedTreeReducer(const Tree& tree, LeafMap leaf, Combine combine, Error error = {}) {
  return OrderedTreeReducer<Tree, Result, LeafMap, Combine, Error>(
      tree, std::move(leaf), std::move(combine), std::move(error));
}

// Stop may end the fold after any child. Shortcuts and invalid handles bypass
// After and the cache. Make After safe to retry. Cycle checks stay active
// without caching. Serialize calls and keep inputs stable.
template<class Tree,class Result,class LeafMap,class Combine,
         class Error=RejectTreeReduceError<Result>,class Stop=NeverStopTreeReduction,
         class After=IgnoreTreeReductionResult,class Shortcut=NoTreeReductionShortcut<Result>,bool CacheResults=true>
class SparseTreeReducer {
 public:
  SparseTreeReducer(const Tree& tree,LeafMap leaf,Combine combine,Error error={},Stop stop={},After after={},Shortcut shortcut={})
      :tree_(tree),leaf_(std::move(leaf)),combine_(std::move(combine)),error_(std::move(error)),
       stop_(std::move(stop)),after_(std::move(after)),shortcut_(std::move(shortcut)),leaves_(tree.leafStorage().Capacity()),
       nodes_(tree.topology()->NodeStorage().Capacity()) {}
  Result Reduce(NodeHandle handle) {
    if(auto known=shortcut_(handle)) return *known;
    if(!handle.IsValid()) return error_(TreeReduceError::InvalidHandle,handle);
    const bool leaf=handle.IsLeaf();const auto index=handle.GetIndex();
    if(index>=(leaf ? leaves_:nodes_)) return error_(leaf ? TreeReduceError::LeafOutOfRange : TreeReduceError::InternalOutOfRange,handle);
    const auto key=handle.GetRaw();
    if constexpr(CacheResults) {
      if(const auto found=values_.find(key);found!=values_.end()) return found->second;
    }
    if(std::find(active_.begin(),active_.end(),key)!=active_.end()) return error_(TreeReduceError::Cycle,handle);
    active_.push_back(key);
    try {
      Result result;
      if(leaf) {
        const auto* block=tree_.GetLeafBlock(handle);
        result=block ? leaf_(*block) : error_(TreeReduceError::MissingLeaf,handle);
      } else {
        const auto* node=tree_.LookupNode(handle);
        if(!node) result=error_(TreeReduceError::MissingInternal,handle);
        else {
          result=Reduce(node->GetChild(0));
          for(uint32_t c=1;c<Tree::N && !stop_(result);++c) result=combine_(result,Reduce(node->GetChild(c)));
        }
      }
      after_(handle,result);
      if constexpr(CacheResults) values_.emplace(key,result);
      active_.pop_back();return result;
    } catch(...) {active_.pop_back();throw;}
  }
  std::size_t CachedNodeCount() const noexcept {return values_.size();}
  const std::unordered_map<uint32_t,Result>& Values() const noexcept {return values_;}
  // Consumes the reducer. Do not query it again.
  std::unordered_map<uint32_t,Result> TakeValues() {return std::move(values_);}
 private:
  const Tree& tree_;LeafMap leaf_;Combine combine_;Error error_;Stop stop_;After after_;Shortcut shortcut_;
  std::size_t leaves_,nodes_;
  std::unordered_map<uint32_t,Result> values_;
  std::vector<uint32_t> active_;
};
template<class Result,class Tree,class LeafMap,class Combine,
         class Error=RejectTreeReduceError<Result>,class Stop=NeverStopTreeReduction,
         class After=IgnoreTreeReductionResult,class Shortcut=NoTreeReductionShortcut<Result>>
auto MakeSparseTreeReducer(const Tree& tree,LeafMap leaf,Combine combine,Error error={},Stop stop={},After after={},Shortcut shortcut={}) {
  return SparseTreeReducer<Tree,Result,LeafMap,Combine,Error,Stop,After,Shortcut>(tree,std::move(leaf),std::move(combine),std::move(error),std::move(stop),std::move(after),std::move(shortcut));
}

template<class Result,class Tree,class LeafMap,class Combine,class Error,
         class Stop,class After,class Shortcut>
auto MakeExternallyMemoizedTreeReducer(const Tree& tree,LeafMap leaf,Combine combine,
    Error error,Stop stop,After after,Shortcut shortcut) {
  return SparseTreeReducer<Tree,Result,LeafMap,Combine,Error,Stop,After,Shortcut,false>(
      tree,std::move(leaf),std::move(combine),std::move(error),std::move(stop),
      std::move(after),std::move(shortcut));
}

}  // namespace veng
