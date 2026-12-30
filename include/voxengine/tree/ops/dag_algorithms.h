#pragma once
#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include "voxengine/tree/data/node_handle.h"
#include "voxengine/core/operation_cache.h"

namespace veng {
struct IgnoreDagImportBegin {
  template<class Handle> void operator()(const Handle&) const noexcept {}
};
struct RejectMappedDagCycle {
  template<class Handle> std::invalid_argument operator()(const Handle&) const {
    return std::invalid_argument("cyclic mapped DAG import");
  }
};
template<class Result> struct NoDagImportShortcut {
  template<class Handle> std::optional<Result> operator()(const Handle&) const {return std::nullopt;}
};

// Resolve bypasses accounting. Begin runs before uncached payloads. Visit
// children in order. Eviction preserves cycle guards. Keep arenas stable,
// lock externally and use nonthrowing hash and equality.
template<class Source,class Result,std::size_t Arity,class IsLeaf,class Children,
         class CopyLeaf,class BuildInternal,class Resolve=NoDagImportShortcut<Result>,
         class Begin=IgnoreDagImportBegin,class Cycle=RejectMappedDagCycle,
         class Hash=std::hash<Source>>
class MappedDagImporter {
 public:
  MappedDagImporter(IsLeaf leaf,Children children,CopyLeaf copy,BuildInternal build,
      Resolve resolve={},Begin begin={},Cycle cycle={},
      std::size_t capacity=std::numeric_limits<std::size_t>::max(),Hash hash={})
      :leaf_(std::move(leaf)),children_(std::move(children)),copy_(std::move(copy)),
       build_(std::move(build)),resolve_(std::move(resolve)),begin_(std::move(begin)),
       cycle_(std::move(cycle)),memo_(capacity,hash),active_(0,hash) {}
  MappedDagImporter(const MappedDagImporter&)=delete;
  MappedDagImporter& operator=(const MappedDagImporter&)=delete;
  Result Import(const Source& source) {
    if(auto resolved=resolve_(source)) return *resolved;
    if(const auto* known=memo_.Find(source)) return *known;
    if(!active_.insert(source).second) throw cycle_(source);
    try {
      begin_(source);
      Result result;
      if(leaf_(source)) result=copy_(source);
      else {
        const auto children=children_(source);
        static_assert(std::tuple_size<decltype(children)>::value==Arity,"DAG child arity mismatch");
        std::array<Result,Arity> mapped{};
        for(std::size_t c=0;c<Arity;++c) mapped[c]=Import(children[c]);
        result=build_(source,mapped);
      }
      memo_.Insert(source,result);active_.erase(source);return result;
    } catch(...) {active_.erase(source);throw;}
  }
  std::size_t CachedNodeCount() const noexcept {return memo_.Size();}
 private:
  IsLeaf leaf_;Children children_;CopyLeaf copy_;BuildInternal build_;
  Resolve resolve_;Begin begin_;Cycle cycle_;
  OperationCache<Source,Result,Hash> memo_;
  std::unordered_set<Source,Hash> active_;
};
template<class Source,class Result,std::size_t Arity,class IsLeaf,class Children,
         class CopyLeaf,class BuildInternal,class Resolve=NoDagImportShortcut<Result>,
         class Begin=IgnoreDagImportBegin,class Cycle=RejectMappedDagCycle,
         class Hash=std::hash<Source>>
auto MakeMappedDagImporter(IsLeaf leaf,Children children,CopyLeaf copy,BuildInternal build,
    Resolve resolve={},Begin begin={},Cycle cycle={},
    std::size_t capacity=std::numeric_limits<std::size_t>::max(),Hash hash={}) {
  return MappedDagImporter<Source,Result,Arity,IsLeaf,Children,CopyLeaf,BuildInternal,Resolve,Begin,Cycle,Hash>(
      std::move(leaf),std::move(children),std::move(copy),std::move(build),
      std::move(resolve),std::move(begin),std::move(cycle),capacity,std::move(hash));
}

// Shortcut handles hits and missing references. Store only new results.
// Build children in order, eagerly or just before descent. Keep views stable,
// synchronize access and reject cycles. Completed children survive failure.
template <class Result, std::size_t Arity, class State, class Shortcut,
          class Terminal, class Children, class Build, class Store>
Result MapDagExternalMemo(const State& root, Shortcut shortcut,
                          Terminal terminal, Children children, Build build,
                          Store store) {
  const auto visit = [&](auto&& self, const State& state) -> Result {
    if (auto known = shortcut(state)) return *known;
    Result result;
    if (auto leaf = terminal(state))
      result = *leaf;
    else {
      std::array<Result, Arity> mapped{};
      if constexpr (std::is_invocable_v<Children, const State&, uint32_t>) {
        for (uint32_t c = 0; c < Arity; ++c)
          mapped[c] = self(self, children(state, c));
      } else {
        const auto source = children(state);
        static_assert(std::tuple_size<decltype(source)>::value == Arity,
                      "DAG arity mismatch");

        for (std::size_t c = 0; c < Arity; ++c)
          mapped[c] = self(self, source[c]);
      }
      result = build(state, mapped);
    }
    store(state, result);
    return result;
  };
  return visit(visit, root);
}

struct MissingDagNode {
  std::runtime_error operator()(NodeHandle) const { return std::runtime_error("missing DAG node"); }
};
// Count physical edges, including repeated slots and one external root edge.
// Expand each shared parent once.
template<class Count=uint32_t,class Tree,class Missing=MissingDagNode>
auto PhysicalReferenceCounts(const Tree& tree,NodeHandle root,
    Count limit=std::numeric_limits<Count>::max(),Missing missing={}) {
  std::unordered_map<uint32_t,Count> references;
  std::unordered_set<uint32_t> expanded;
  if(!limit) throw std::invalid_argument("zero reference count limit");
  if(root.IsValid()) references.emplace(root.GetRaw(),Count{1});
  auto visit=[&](auto&& self,NodeHandle handle)->void {
    if(!handle.IsInternal() || !expanded.insert(handle.GetRaw()).second) return;
    const auto* node=tree.LookupNode(handle);
    if(!node) throw missing(handle);
    for(uint32_t child=0;child<Tree::N;++child) {
      const auto next=node->GetChild(child);
      if(!next.IsValid()) continue;
      auto found=references.emplace(next.GetRaw(),Count{1});
      if(!found.second && found.first->second<limit) ++found.first->second;
      self(self,next);
    }
  };
  visit(visit,root);
  return references;
}
// Structural height from any root. Missing children and leaves have height zero.
template<class Tree,class Missing=MissingDagNode>
uint32_t DagHeight(const Tree& tree,NodeHandle root,Missing missing={}) {
  struct Entry {uint32_t height=0;bool complete=false;};
  std::unordered_map<uint32_t,Entry> memo;
  auto visit=[&](auto&& self,NodeHandle h)->uint32_t {
    if(!h.IsValid() || h.IsLeaf()) return 0;
    auto found=memo.find(h.GetRaw());
    if(found!=memo.end()) {
      if(!found->second.complete) throw std::invalid_argument("cyclic DAG height query");
      return found->second.height;
    }
    const auto* node=tree.LookupNode(h);
    if(!node) throw missing(h);
    memo.emplace(h.GetRaw(),Entry{});
    try {
      uint32_t height=0;
      for(uint32_t c=0;c<Tree::N;++c) height=std::max(height,self(self,node->GetChild(c))+1u);
      memo.at(h.GetRaw())={height,true};
      return height;
    } catch(...) {memo.erase(h.GetRaw());throw;}
  };
  return visit(visit,root);
}

// Reuse one arena pair and fixed policies across roots. Zero may be valid.
// The caller publishes roots. Completed descendants survive failure.
template<class Handle,std::size_t Arity,class IsLeaf,class Children,
         class CopyLeaf,class BuildInternal,class Hash=std::hash<Handle>>
class ReachableDagImporter {
 public:
  ReachableDagImporter(IsLeaf leaf,Children children,CopyLeaf copy,BuildInternal build)
      :leaf_(std::move(leaf)),children_(std::move(children)),copy_(std::move(copy)),build_(std::move(build)) {}
  ReachableDagImporter(const ReachableDagImporter&)=delete;
  ReachableDagImporter& operator=(const ReachableDagImporter&)=delete;
  Handle Import(Handle source) {
    const auto known=memo_.find(source);
    if(known!=memo_.end()) {
      if(!known->second.complete) throw std::invalid_argument("cyclic reachable DAG import");
      return known->second.handle;
    }
    memo_.emplace(source,Entry{});
    try {
      Handle result;
      if(leaf_(source)) result=copy_(source);
      else {
        auto children=children_(source);
        static_assert(std::tuple_size<decltype(children)>::value==Arity,"DAG child arity mismatch");
        for(std::size_t c=0;c<Arity;++c) children[c]=Import(children[c]);
        result=build_(source,children);
      }
      memo_.at(source)={result,true};
      return result;
    } catch(...) {memo_.erase(source);throw;}
  }
  std::size_t CopiedNodeCount() const noexcept {return memo_.size();}
 private:
  struct Entry {Handle handle{};bool complete=false;};
  IsLeaf leaf_;Children children_;CopyLeaf copy_;BuildInternal build_;
  std::unordered_map<Handle,Entry,Hash> memo_;
};
template<class Handle,std::size_t Arity,class IsLeaf,class Children,class CopyLeaf,class BuildInternal>
auto MakeReachableDagImporter(IsLeaf leaf,Children children,CopyLeaf copy,BuildInternal build) {
  return ReachableDagImporter<Handle,Arity,IsLeaf,Children,CopyLeaf,BuildInternal>(
      std::move(leaf),std::move(children),std::move(copy),std::move(build));
}
} // namespace veng
