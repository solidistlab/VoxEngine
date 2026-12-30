#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <algorithm>
#include <functional>
#include <limits>
#include <map>
#include <utility>
#include <vector>

namespace veng {

// Directed union preserves the requested representative.
template <class Parents, class Index>
Index FindSetHalving(Parents& parents, Index index) {
  while (parents[index] != index) {
    parents[index] = parents[parents[index]];
    index = parents[index];
  }
  return index;
}
template <class Parents, class Index>
Index FindSetCompressed(Parents& parents, Index index) {
  Index root = index;
  while (parents[root] != root) root = parents[root];
  while (index != root) {
    const Index next = parents[index];
    parents[index] = root;
    index = next;
  }
  return root;
}
template <class Parents, class Index>
void JoinSetsDirected(Parents& parents, Index from, Index to) {
  parents[FindSetHalving(parents, from)] = FindSetHalving(parents, to);
}
// Accessors support intrusive and indexed records.
template <class Index, class Parent>
Index FindSetCompressedBy(Index index, Parent parent) {
  Index root = index;
  while (parent(root) != root) root = parent(root);
  while (parent(index) != index) {
    auto next = parent(index);
    parent(index) = root;
    index = next;
  }
  return root;
}
template <class Index, class Parent, class Rank, class Merge>
Index JoinSetsByRank(Index first, Index second, Parent parent, Rank rank,
                     Merge merge) {
  first = FindSetCompressedBy(first, parent);
  second = FindSetCompressedBy(second, parent);
  if (first == second) return first;
  if (rank(first) < rank(second)) std::swap(first, second);
  parent(second) = first;
  merge(first, second);
  if (rank(first) == rank(second)) ++rank(first);
  return first;
}

}  // namespace veng
