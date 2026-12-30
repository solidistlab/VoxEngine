#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <tuple>
#include <unordered_map>
#include <utility>
#include "voxengine/tree/data/node_handle.h"

namespace veng {

enum class MultiTreeEvent { Visit, CacheHit, Leaf, Internal };
struct IgnoreMultiTreeEvents { void operator()(MultiTreeEvent) const noexcept {} };
struct DefaultMultiTreeMetadata {
  template <typename Node, typename Tree> void operator()(Node&, const Tree&) const {}
};
struct RejectMissingMultiTreeNode {
  std::runtime_error operator()(std::size_t, NodeHandle) const {
    return std::runtime_error("multi-input tree transform: missing internal node");
  }
};

namespace detail {
template <std::size_t Count> struct MultiTreeKeyHash {
  std::size_t operator()(const std::array<uint32_t, Count>& key) const noexcept {
    std::size_t hash = 0;
    for (auto value : key) hash ^= std::size_t(value) + 0x9e3779b9u + (hash << 6) + (hash >> 2);
    return hash;
  }
};
template <typename Destination, typename... Input, typename LeafOp,
          typename FinalizeNode, typename MissingNode, typename Observer, std::size_t... I>
NodeHandle TransformTreeInputsImpl(
    Destination& destination, const std::tuple<const Input&...>& inputs,
    const std::array<NodeHandle, sizeof...(Input)>& roots, LeafOp& leafOp,
    FinalizeNode& finalize, MissingNode& missing, Observer& observe,
    std::index_sequence<I...>) {
  static_assert(sizeof...(Input) >= 2, "multi-input transform requires at least two trees");
  static_assert(((Input::N == Destination::N) && ...), "tree arities must match");
  using Handles = std::array<NodeHandle, sizeof...(Input)>;
  using Key = std::array<uint32_t, sizeof...(Input)>;
  struct Entry { NodeHandle handle = NodeHandle::Invalid(); bool complete = false; };
  std::unordered_map<Key, Entry, MultiTreeKeyHash<sizeof...(Input)>> memo;
  const auto visit = [&](auto&& self, const Handles& handles) -> NodeHandle {
    observe(MultiTreeEvent::Visit);
    if ((!handles[I].IsValid() && ...)) return NodeHandle::Invalid();
    const Key key{handles[I].GetRaw()...};
    const auto found = memo.find(key);
    if (found != memo.end()) {
      if (!found->second.complete) throw std::invalid_argument("cyclic multi-input tree transform");
      observe(MultiTreeEvent::CacheHit);
      return found->second.handle;
    }
    memo.emplace(key, Entry{});
    try {
      NodeHandle result;
      if ((!handles[I].IsInternal() && ...)) {
        observe(MultiTreeEvent::Leaf);
        result = destination.CreateLeaf(leafOp(std::get<I>(inputs).GetLeafBlock(handles[I])...));
      } else {
        const auto nodes = std::make_tuple((handles[I].IsInternal()
            ? std::get<I>(inputs).LookupNode(handles[I]) : nullptr)...);
        const auto checkNode = [&](std::size_t index, NodeHandle h, const auto* node) {
          if (h.IsInternal() && !node) {
            throw missing(index, h);
          }
        };
        (checkNode(I, handles[I], std::get<I>(nodes)), ...);
        typename Destination::Node node;
        for (uint32_t child = 0; child < Destination::N; ++child) {
          const Handles next{(std::get<I>(nodes) ? std::get<I>(nodes)->GetChild(child) : handles[I])...};
          node.SetChild(child, self(self, next));
        }
        observe(MultiTreeEvent::Internal);
        finalize(node, destination);
        result = destination.BuildInternal(node);
      }
      // Recursion can invalidate map references.
      memo.at(key) = {result, true};
      return result;
    } catch (...) {
      memo.erase(key);
      throw;
    }
  };
  return visit(visit, roots);
}
}  // namespace detail

/// Align blocks and arity. Broadcast terminal blocks unchanged. All-invalid
/// tuples stay sparse. Missing leaves yield null pointers. Missing nodes throw.
/// Keep input arenas stable, callbacks position-independent and writes append-only.
template <typename Destination, typename... Input, typename LeafOp,
          typename FinalizeNode = DefaultMultiTreeMetadata,
          typename MissingNode = RejectMissingMultiTreeNode,
          typename Observer = IgnoreMultiTreeEvents>
NodeHandle TransformTreeInputs(
    Destination& destination, const std::tuple<const Input&...>& inputs,
    const std::array<NodeHandle, sizeof...(Input)>& roots, LeafOp leafOp,
    FinalizeNode finalize = {}, MissingNode missing = {}, Observer observe = {}) {
  return detail::TransformTreeInputsImpl(destination, inputs, roots, leafOp,
      finalize, missing, observe, std::index_sequence_for<Input...>{});
}

}  // namespace veng
