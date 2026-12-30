#pragma once
#include <cstddef>
#include <cstdint>

namespace veng {
// Buckets form contiguous runs in a shared chain. Skip continuations on lookup
// and keep them with the preceding run on reindex. The caller locks the chain
// and keeps links stable. Hash, equality and view access must not throw.
inline constexpr uint64_t LinkedBucketContinuation =
    UINT64_C(0x8000000000000000);
inline constexpr uint64_t LinkedBucketIndexMask = UINT64_C(0x7fffffffffffffff);

template <class View, class Equal>
auto FindLinkedBucketEntry(const View& view, std::size_t bucket,
                           Equal equal) noexcept {
  auto link = view.Predecessor(bucket);
  auto* node = link ? view.Read(link) : nullptr;
  while (node) {
    // Compare before testing the run boundary.
    if (equal(node)) return node;
    if ((view.Tag(node) & LinkedBucketIndexMask) != bucket)
      return decltype(node){};
    do {
      node = view.Read(view.NextLink(node));
    } while (node && (view.Tag(node) & LinkedBucketContinuation));
  }
  return node;
}

// Install the old head in a zeroed table before reindexing.
template <class View, class Bucket>
void ReindexLinkedBucketChains(View& view, Bucket bucketFor) noexcept {
  auto scan = view.HeadLink();
  while (auto* node = view.Read(scan)) {
    const auto bucket = bucketFor(node);
    view.SetTag(node, bucket);
    auto* last = node;
    auto* next = view.Read(view.NextLink(last));
    while (next && (view.Tag(next) & LinkedBucketContinuation)) {
      view.SetTag(next, bucket | LinkedBucketContinuation);
      last = next;
      next = view.Read(view.NextLink(last));
    }
    if (auto preceding = view.Predecessor(bucket)) {
      view.Write(view.NextLink(last), view.Read(preceding));
      view.Write(preceding, node);
      view.Write(scan, next);
    } else {
      view.SetPredecessor(bucket, scan);
      scan = view.NextLink(last);
    }
  }
}

template <class View>
void InsertLinkedBucketEntry(View& view, typename View::Entry* node,
                             std::size_t bucket) noexcept {
  view.SetTag(node, bucket);
  if (auto preceding = view.Predecessor(bucket)) {
    view.Write(view.NextLink(node), view.Read(preceding));
    view.Write(preceding, node);
  } else {
    auto head = view.HeadLink();
    if (auto* old = view.Read(head))
      view.SetPredecessor(view.Tag(old) & LinkedBucketIndexMask,
                          view.NextLink(node));
    view.SetPredecessor(bucket, head);
    view.Write(view.NextLink(node), view.Read(head));
    view.Write(head, node);
  }
}
}  // namespace veng
