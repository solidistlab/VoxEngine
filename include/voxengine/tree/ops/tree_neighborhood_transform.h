#pragma once

#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include "voxengine/tree/ops/tree_multi_transform.h"

namespace veng {

/// Calls share a cache. Key every input that affects the result. Keep arenas
/// and policies stable. Serialize calls and avoid reentry. Terminals return
/// destination handles. Completed children survive failure. The caller publishes roots.
template <typename Destination, typename State, typename MakeKey, typename Hash,
          typename Prune, typename Terminal, typename BuildTerminal, typename Descend,
          typename Finalize = DefaultMultiTreeMetadata, typename Observer = IgnoreMultiTreeEvents>
class NeighborhoodTransformOperation {
  using Key = std::decay_t<decltype(std::declval<MakeKey&>()(
      std::declval<const State&>(), uint32_t{}))>;
  struct Entry { NodeHandle handle = NodeHandle::Invalid(); bool complete = false; };
 public:
  NeighborhoodTransformOperation(Destination& destination, MakeKey makeKey, Hash hash,
      Prune prune, Terminal terminal, BuildTerminal build, Descend descend,
      Finalize finalize = {}, Observer observe = {})
      : destination_(destination), makeKey_(std::move(makeKey)), prune_(std::move(prune)),
        terminal_(std::move(terminal)), build_(std::move(build)), descend_(std::move(descend)),
        finalize_(std::move(finalize)), observe_(std::move(observe)), memo_(0, hash) {}
  NeighborhoodTransformOperation(const NeighborhoodTransformOperation&) = delete;
  NeighborhoodTransformOperation& operator=(const NeighborhoodTransformOperation&) = delete;

  NodeHandle Transform(const State& root, uint32_t levels) { return Visit(root, levels); }
  std::size_t CachedStateCount() const noexcept { return memo_.size(); }

 private:
  NodeHandle Visit(const State& state, uint32_t remaining) {
    observe_(MultiTreeEvent::Visit);
    if (prune_(state, remaining)) return NodeHandle::Invalid();
    const auto key = makeKey_(state, remaining);
    const auto found = memo_.find(key);
    if (found != memo_.end()) {
      if (!found->second.complete) throw std::invalid_argument("cyclic neighborhood transform state");
      observe_(MultiTreeEvent::CacheHit);
      return found->second.handle;
    }
    memo_.emplace(key, Entry{});
    try {
      NodeHandle result;
      if (terminal_(state, remaining)) {
        result = build_(state, remaining, destination_);
      } else {
        if (remaining == 0) throw std::invalid_argument("nonterminal neighborhood at depth limit");
        typename Destination::Node node;
        for (uint32_t child = 0; child < Destination::N; ++child)
          node.SetChild(child, Visit(descend_(state, child, remaining), remaining - 1));
        observe_(MultiTreeEvent::Internal);
        finalize_(node, destination_);
        result = destination_.BuildInternal(node);
      }
      memo_.at(key) = {result, true};
      return result;
    } catch (...) {
      memo_.erase(key);
      throw;
    }
  }
  Destination& destination_;
  MakeKey makeKey_;
  Prune prune_;
  Terminal terminal_;
  BuildTerminal build_;
  Descend descend_;
  Finalize finalize_;
  Observer observe_;
  std::unordered_map<Key, Entry, Hash> memo_;
};

template <typename State, typename Destination, typename MakeKey, typename Hash,
          typename Prune, typename Terminal, typename BuildTerminal, typename Descend,
          typename Finalize = DefaultMultiTreeMetadata, typename Observer = IgnoreMultiTreeEvents>
auto MakeNeighborhoodTransformOperation(Destination& destination, MakeKey makeKey, Hash hash,
    Prune prune, Terminal terminal, BuildTerminal build, Descend descend,
    Finalize finalize = {}, Observer observe = {}) {
  return NeighborhoodTransformOperation<Destination, State, MakeKey, Hash, Prune,
      Terminal, BuildTerminal, Descend, Finalize, Observer>(destination, std::move(makeKey),
      std::move(hash), std::move(prune), std::move(terminal), std::move(build),
      std::move(descend), std::move(finalize), std::move(observe));
}

/// Cache lifetime is one call.
template <typename Destination, typename State, typename MakeKey, typename Hash,
          typename Prune, typename Terminal, typename BuildTerminal, typename Descend,
          typename Finalize = DefaultMultiTreeMetadata, typename Observer = IgnoreMultiTreeEvents>
NodeHandle TransformTreeNeighborhoods(Destination& destination, const State& root, uint32_t levels,
    MakeKey makeKey, Hash hash, Prune prune, Terminal terminal, BuildTerminal build,
    Descend descend, Finalize finalize = {}, Observer observe = {}) {
  auto operation = MakeNeighborhoodTransformOperation<State>(destination, std::move(makeKey),
      std::move(hash), std::move(prune), std::move(terminal), std::move(build),
      std::move(descend), std::move(finalize), std::move(observe));
  return operation.Transform(root, levels);
}

}  // namespace veng
