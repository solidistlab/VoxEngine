#pragma once
#include <cstddef>

namespace veng {
template <class Handle, class Next, class Equal>
Handle FindBucketChain(Handle first, Handle invalid, Next next, Equal equal) {
  for (auto entry = first; entry != invalid; entry = next(entry))
    if (equal(entry)) return entry;
  return invalid;
}
// Publish the new head only after Create succeeds.
template <class Handle, class Create>
Handle PrependBucketEntry(Handle& bucket, Create create) {
  auto entry = create(bucket);
  bucket = entry;
  return entry;
}
template <class Entries, class Buckets, class Hash, class SetNext>
void RehashIndexedBuckets(const Entries& entries, Buckets& buckets, Hash hash,
                          SetNext next) {
  for (std::size_t i = 0; i < entries.size(); ++i) {
    auto bucket = hash(entries[i]) & (buckets.size() - 1);
    next(i, buckets[bucket]);
    buckets[bucket] = static_cast<typename Buckets::value_type>(i);
  }
}
template <class Node, class Next>
bool UnlinkBucketEntry(Node*& first, Node* target, Next next) {
  auto** link = &first;
  while (*link && *link != target) link = &next(*link);
  if (!*link) return false;
  *link = next(target);
  return true;
}
// Join buckets in ascending order without allocating entries.
template <class Node, class Next>
Node* ConcatenateBucketChains(Node** buckets, std::size_t count, Next next) {
  Node* first = nullptr;
  auto** tail = &first;
  for (std::size_t i = 0; i < count; ++i)
    if (auto* entry = buckets[i]) {
      *tail = entry;
      while (*tail) tail = &next(*tail);
    }
  *tail = nullptr;
  return first;
}
template <class Node, class Next, class Bucket>
void RedistributeBucketChain(Node* first, Node** buckets, Next next,
                             Bucket bucket) {
  while (first) {
    auto* following = next(first);
    auto at = bucket(first);
    next(first) = buckets[at];
    buckets[at] = first;
    first = following;
  }
}
}  // namespace veng
