#pragma once

#include <array>
#include <cstdint>
#include <stdexcept>
#include <unordered_map>
#include <utility>
#include "voxengine/tree/data/node_handle.h"

namespace veng {

// Begin runs before descent on each valid cache miss.
enum class ImportEvent { Visit, CacheHit, Leaf, Internal, Begin };
struct IgnoreImportEvents { void operator()(ImportEvent) const noexcept {} };

struct IgnoreImportedNode { void operator()(NodeHandle,NodeHandle) const noexcept {} };

struct CopyImportedLeaf {
  template <typename Block> Block operator()(const Block& block) const { return block; }
};
struct CopyImportedNode {
  template <typename Node, std::size_t N, typename Destination>
  Node operator()(const Node& old, const std::array<NodeHandle, N>& children,
                  const Destination&) const {
    Node node = old;
    for (uint32_t child = 0; child < N; ++child) node.SetChild(child, children[child]);
    return node;
  }
};
struct RejectMissingTreePayload {
  NodeHandle operator()(NodeHandle) const {
    throw std::invalid_argument("missing tree payload");
  }
};
struct ReturnInvalidTreePayload {
  NodeHandle operator()(NodeHandle) const noexcept { return NodeHandle::Invalid(); }
};

/// Reuse only with the same live arenas and policies. Synchronize writers
/// and keep existing payloads intact. Custom policies must update derived
/// metadata. Failure may leave unreachable nodes. Roots stay unchanged.
template <typename Source, typename Destination = Source,
          typename LeafCopy = CopyImportedLeaf, typename NodeCopy = CopyImportedNode,
          typename Missing = RejectMissingTreePayload, typename Observer = IgnoreImportEvents, typename AfterImport = IgnoreImportedNode>
class TreeImporter {
 public:
  TreeImporter(const Source& source, Destination& destination, LeafCopy leaf = {},
               NodeCopy node = {}, Missing missing = {}, Observer observer = {}, AfterImport afterImport = {})
      : source_(source), destination_(destination), leaf_(std::move(leaf)),
        node_(std::move(node)), missing_(std::move(missing)), observer_(std::move(observer)), afterImport_(std::move(afterImport)) {
    static_assert(Source::N == Destination::N, "import requires matching arity");
  }
  TreeImporter(const TreeImporter&) = delete;
  TreeImporter& operator=(const TreeImporter&) = delete;

  NodeHandle Import(NodeHandle handle) {
    observer_(ImportEvent::Visit);
    if (!handle.IsValid()) return NodeHandle::Invalid();
    const auto key = handle.GetRaw();
    const auto found = converted_.find(key);
    if (found != converted_.end()) {
      if (!found->second.complete) throw std::invalid_argument("cyclic tree import");
      observer_(ImportEvent::CacheHit);
      return found->second.handle;
    }
    converted_.emplace(key, Entry{});
    try {
      observer_(ImportEvent::Begin);
      NodeHandle result;
      if (handle.IsLeaf()) {
        const auto* block = source_.GetLeafBlock(handle);
        if (block) {
          observer_(ImportEvent::Leaf);
          result = destination_.CreateLeaf(leaf_(*block));
        } else result = missing_(handle);
      } else {
        const auto* old = source_.LookupNode(handle);
        if (!old) {
          result = missing_(handle);
        } else {
          // Recursion can rehash the map. Look up the entry again.
          std::array<NodeHandle, Source::N> children{};
          for (uint32_t child = 0; child < Source::N; ++child)
            children[child] = Import(old->GetChild(child));
          observer_(ImportEvent::Internal);
          result = destination_.BuildInternal(node_(*old, children, destination_));
        }
      }
      afterImport_(handle,result);
      converted_.at(key) = {result, true};
      return result;
    } catch (...) {
      converted_.erase(key);
      throw;
    }
  }
  std::size_t CachedNodeCount() const noexcept { return converted_.size(); }
  bool IsBoundTo(const Source& source, const Destination& destination) const noexcept {
    return &source == &source_ && &destination == &destination_;
  }

 private:
  struct Entry { NodeHandle handle = NodeHandle::Invalid(); bool complete = false; };
  const Source& source_;
  Destination& destination_;
  LeafCopy leaf_;
  NodeCopy node_;
  Missing missing_;
  Observer observer_;
  AfterImport afterImport_;
  std::unordered_map<uint32_t, Entry> converted_;
};

template <typename Source, typename Destination, typename LeafCopy = CopyImportedLeaf,
          typename NodeCopy = CopyImportedNode, typename Missing = RejectMissingTreePayload, typename Observer = IgnoreImportEvents, typename AfterImport = IgnoreImportedNode>
auto MakeTreeImporter(const Source& source, Destination& destination,
                      LeafCopy leaf = {}, NodeCopy node = {}, Missing missing = {}, Observer observer = {}, AfterImport afterImport = {}) {
  return TreeImporter<Source, Destination, LeafCopy, NodeCopy, Missing, Observer, AfterImport>(
      source, destination, std::move(leaf), std::move(node), std::move(missing), std::move(observer), std::move(afterImport));
}

}  // namespace veng
