#pragma once
#include "voxengine/core/linked_bucket_chain.h"
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <shared_mutex>
#include <stdexcept>
#include <vector>
namespace veng {
// Non-owning cache. Keys and results must outlive entries. Clear retains buckets.
// Rehash preserves link and tag order. Hash and equality must not throw.
// Lock structural access and Unlocked calls. Finish all calls before destruction.
template<class Policy>
struct LinkedResultCache {
  using Key=typename Policy::Key;
  using Result=typename Policy::Result;
  static constexpr uint64_t kContinuationBit =
      UINT64_C(0x8000000000000000);
  static constexpr uint64_t kBucketMask =
      UINT64_C(0x7FFFFFFFFFFFFFFF);

  struct Entry {
    uintptr_t next = 0;
    uint64_t tag = 0;
    Key key{};
    Result result = nullptr;
  };

  struct ChainView {
    using Entry = typename LinkedResultCache::Entry;
    uintptr_t* slots;
    size_t count;
    uintptr_t* HeadLink() const noexcept { return slots + count; }
    uintptr_t* NextLink(Entry* node) const noexcept { return &node->next; }
    Entry* Read(uintptr_t* link) const noexcept { return EntryFromWord(*link); }
    void Write(uintptr_t* link, Entry* node) const noexcept { *link = EntryWord(node); }
    uint64_t Tag(Entry* node) const noexcept { return node->tag; }
    void SetTag(Entry* node, uint64_t tag) const noexcept { node->tag = tag; }
    uintptr_t* Predecessor(size_t bucket) const noexcept { return LinkFromWord(slots[bucket]); }
    void SetPredecessor(size_t bucket, uintptr_t* link) const noexcept { slots[bucket] = LinkWord(link); }
  };

  explicit LinkedResultCache(size_t configuredBucketCount)
      : bucketCount(configuredBucketCount) {
    if (bucketCount < 4u ||
        (bucketCount & (bucketCount - 1u)) != 0u) {
      throw std::invalid_argument(
          Policy::InvalidBuckets());
    }
  }

  ~LinkedResultCache() { ClearUnlocked(); }

  static Entry* EntryFromWord(uintptr_t word) noexcept {
    return reinterpret_cast<Entry*>(word);
  }

  static uintptr_t EntryWord(Entry* entry) noexcept {
    return reinterpret_cast<uintptr_t>(entry);
  }

  static uintptr_t* LinkFromWord(uintptr_t word) noexcept {
    return reinterpret_cast<uintptr_t*>(word);
  }

  static uintptr_t LinkWord(uintptr_t* link) noexcept {
    return reinterpret_cast<uintptr_t>(link);
  }

  static bool KeysEqual(const Key& a,const Key& b) noexcept {return Policy::Equal(a,b);}

  size_t BucketFor(const Key& key,size_t count) const noexcept {return static_cast<size_t>(Policy::Hash(key))&(count-1u);}

  typename Policy::FindResult FindUnlocked(const Key& key) const noexcept {
    if (!slots) return {};
    const ChainView view{slots.get(), bucketCount};
    auto* node = FindLinkedBucketEntry(view, BucketFor(key, bucketCount),
        [&](Entry* entry) { return KeysEqual(entry->key, key); });
    return node ? typename Policy::FindResult{node->result, true} : typename Policy::FindResult{};
  }

  static size_t PowerOfTwoCeiling(size_t value) {
    size_t result = 4u;
    while (result < value) {
      if (result >
          (std::numeric_limits<size_t>::max)() / 2u) {
        throw std::runtime_error(
            Policy::BucketOverflow());
      }
      result *= 2u;
    }
    return result;
  }

  uint64_t CurrentOwnedBytes() const noexcept {
    const uint64_t slotBytes = slots
        ? static_cast<uint64_t>(bucketCount + 1u) *
              sizeof(uintptr_t)
        : 0u;
    return slotBytes +
           static_cast<uint64_t>(size) * sizeof(Entry);
  }

  void UpdatePeak() noexcept {
    peakOwnedBytes =
        (std::max)(peakOwnedBytes, CurrentOwnedBytes());
  }

  void AllocateInitialSlots(size_t newSize) {

    const size_t needed = newSize + 1u;
    const size_t candidate = PowerOfTwoCeiling(needed);
    const size_t newBucketCount =
        (std::max)(bucketCount, candidate);
    slots.reset(new uintptr_t[newBucketCount + 1u]());
    bucketCount = newBucketCount;
    threshold = newBucketCount;
    UpdatePeak();
  }

  void Rehash(size_t newBucketCount) {
    std::unique_ptr<uintptr_t[]> replacement(
        new uintptr_t[newBucketCount + 1u]());
    peakOwnedBytes = (std::max)(
        peakOwnedBytes,
        static_cast<uint64_t>(
            bucketCount + 1u + newBucketCount + 1u) *
                sizeof(uintptr_t) +
            static_cast<uint64_t>(size) * sizeof(Entry));

    replacement[newBucketCount] = slots[bucketCount];
    ChainView view{replacement.get(), newBucketCount};
    ReindexLinkedBucketChains(view,
        [&](Entry* entry) { return BucketFor(entry->key, newBucketCount); });

    slots = std::move(replacement);
    bucketCount = newBucketCount;
    threshold = newBucketCount;
    UpdatePeak();
  }

  void EnsureCapacityForInsert(size_t newSize) {
    if (!slots) {
      AllocateInitialSlots(newSize);
      return;
    }
    if (newSize <= threshold) return;
    const size_t grownTarget =
        size > (std::numeric_limits<size_t>::max)() - size / 2u
            ? (std::numeric_limits<size_t>::max)()
            : size + size / 2u;
    const size_t target = (std::max)(newSize, grownTarget);
    if (target == (std::numeric_limits<size_t>::max)()) {
      throw std::runtime_error(
          Policy::SizeOverflow());
    }
    const size_t newBucketCount =
        PowerOfTwoCeiling(target + 1u);
    if (newBucketCount != bucketCount) {
      Rehash(newBucketCount);
    }
  }

  void RawLink(Entry* entry) noexcept {
    ChainView view{slots.get(), bucketCount};
    InsertLinkedBucketEntry(view, entry, BucketFor(entry->key, bucketCount));
    ++size;
    UpdatePeak();
  }

  typename Policy::InsertResult
  InsertIfAbsentUnlocked(
      const Key& key,
      Result result) {

    if (size >
        Policy::ClearThreshold) {
      ClearUnlocked();
    }
    const auto existing = FindUnlocked(key);
    if (existing.found) {
      return {existing.result, false};
    }
    if (size == (std::numeric_limits<size_t>::max)()) {
      throw std::runtime_error(
          Policy::SizeOverflow());
    }
    EnsureCapacityForInsert(size + 1u);
    std::unique_ptr<Entry> entry(new Entry);
    entry->key = key;
    entry->result = result;
    Entry* inserted = entry.release();
    RawLink(inserted);
    return {result, true};
  }

  void ClearUnlocked() noexcept {
    if (!slots) {
      size = 0;
      return;
    }
    Entry* current = EntryFromWord(slots[bucketCount]);
    while (current != nullptr) {
      Entry* next = EntryFromWord(current->next);
      delete current;
      current = next;
    }

    std::memset(slots.get(), 0,
                (bucketCount + 1u) * sizeof(uintptr_t));
    size = 0;
  }

  std::vector<typename Policy::DebugEntry>
  DebugGlobalOrderUnlocked() const {
    std::vector<
        typename Policy::DebugEntry> result;
    result.reserve(size);
    Entry* current = slots
        ? EntryFromWord(slots[bucketCount])
        : nullptr;
    while (current != nullptr) {
      result.push_back({current->tag, current->result});
      current = EntryFromWord(current->next);
    }
    return result;
  }

  size_t bucketCount = 0;
  size_t size = 0;
  size_t threshold = 0;
  std::unique_ptr<uintptr_t[]> slots;
  uint64_t peakOwnedBytes = 0;
  mutable std::shared_mutex mutex;
};
} // namespace veng
