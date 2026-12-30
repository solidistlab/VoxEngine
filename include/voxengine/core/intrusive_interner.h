#pragma once
#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <shared_mutex>
#include <stdexcept>
#include <utility>
#include <vector>
namespace veng {
struct IntrusiveInternerStats {
  uint64_t live=0,peakLive=0,reused=0,released=0,bucketCount=0,rehashCount=0,
           collisionComparisons=0,maximumChainLength=0;
};
// Weak interning. Hits add no references. Release losing candidates unlocked.
// Locked callbacks must not throw or reenter. Stop all access before the final
// DetachAllAndReleaseBuckets call.
template<class Policy>
class IntrusiveInterner final {
 public:
  using Object=typename Policy::Object;
  IntrusiveInterner(Policy policy,std::size_t bucketCount,std::size_t threshold)
      :policy_(std::move(policy)),buckets_(bucketCount,nullptr),mask_(bucketCount-1u),threshold_(threshold) {
    if(!bucketCount || (bucketCount&(bucketCount-1u))) throw std::invalid_argument("interner buckets must be a power of two");
  }
  Object* Intern(Object* candidate) {
    const uint32_t lowHash = HashLow32(*candidate);
    Object* duplicate = nullptr;
    {
      std::shared_lock<std::shared_mutex> readLock(mutex_);
      duplicate = FindLocked(*candidate, lowHash);
    }
    if (duplicate != nullptr) {
      reused_.fetch_add(1u, std::memory_order_relaxed);
      policy_.Release(candidate);
      return duplicate;
    }

    {
      std::unique_lock<std::shared_mutex> writeLock(mutex_);
      duplicate = FindLocked(*candidate, lowHash);
      if (duplicate == nullptr) {
        const size_t bucketIndex =
            static_cast<size_t>(lowHash) & mask_;
        policy_.Next(*candidate) = buckets_[bucketIndex];
        buckets_[bucketIndex] = candidate;
        policy_.Attach(*candidate);
        ++liveCount_;
        peakLiveCount_ = (std::max)(peakLiveCount_, liveCount_);
        policy_.Inserted();

        size_t chainLength = 0;
        for (Object* item = buckets_[bucketIndex];
             item != nullptr; item = policy_.Next(*item)) {
          ++chainLength;
        }
        maximumChainLength_ =
            (std::max)(maximumChainLength_, chainLength);
        if (liveCount_ > threshold_) RehashLocked();
      }
    }

    if (duplicate != nullptr) {
      reused_.fetch_add(1u, std::memory_order_relaxed);
      policy_.Release(candidate);
      return duplicate;
    }
    return candidate;
  }

  void UnlinkReleased(Object* object) {
    std::unique_lock<std::shared_mutex> writeLock(mutex_);
    const size_t bucketIndex =
        static_cast<size_t>(HashLow32(*object)) & mask_;
    Object** link = &buckets_[bucketIndex];
    while (*link != nullptr && *link != object) {
      link = &policy_.Next(**link);
    }
    if (*link != object || !policy_.Owns(*object) || liveCount_ == 0u) {
      throw std::runtime_error(
          policy_.MissingMessage());
    }
    *link = policy_.Next(*object);
    policy_.Next(*object) = nullptr;
    policy_.Detach(*object);
    --liveCount_;
    ++releasedCount_;
    policy_.Unlinked();
  }

  template<class Stats=IntrusiveInternerStats> Stats Snapshot() const {
    std::shared_lock<std::shared_mutex> readLock(mutex_);
    Stats result;
    result.live = liveCount_;
    result.peakLive = peakLiveCount_;
    result.reused = reused_.load(std::memory_order_relaxed);
    result.released = releasedCount_;
    result.bucketCount = buckets_.size();
    result.rehashCount = rehashCount_;
    result.collisionComparisons =
        collisionComparisons_.load(std::memory_order_relaxed);
    result.maximumChainLength = maximumChainLength_;
    return result;
  }

  std::vector<const Object*> DebugBucketChain(
      size_t bucketIndex) const {
    std::shared_lock<std::shared_mutex> readLock(mutex_);
    if (bucketIndex >= buckets_.size()) {
      throw std::out_of_range(
          policy_.BucketMessage());
    }
    std::vector<const Object*> result;
    for (Object* item = buckets_[bucketIndex];
         item != nullptr; item = policy_.Next(*item)) {
      result.push_back(item);
    }
    return result;
  }

  void DetachAllAndReleaseBuckets() noexcept {
    std::unique_lock<std::shared_mutex> writeLock(mutex_);
    for (Object* head : buckets_) {
      for (Object* item = head; item != nullptr;
           item = policy_.Next(*item)) {
        policy_.Detach(*item);
      }
    }
    std::vector<Object*>().swap(buckets_);
    mask_ = 0;
    threshold_ = 0;
    liveCount_ = 0;
  }

 private:
  uint32_t HashLow32(const Object& object) const noexcept {return policy_.Hash(object);}

  Object* FindLocked(
      const Object& candidate,
      uint32_t lowHash) const noexcept {
    const size_t bucketIndex = static_cast<size_t>(lowHash) & mask_;
    for (Object* item = buckets_[bucketIndex]; item != nullptr;
         item = policy_.Next(*item)) {
      if (policy_.Equal(*item,candidate)) {
        return item;
      }
      collisionComparisons_.fetch_add(1u, std::memory_order_relaxed);
    }
    return nullptr;
  }

  void RehashLocked() {
    const size_t oldBucketCount = buckets_.size();
    Object* linearHead = nullptr;
    Object** linearTail = &linearHead;
    for (Object* head : buckets_) {
      Object* item = head;
      while (item != nullptr) {
        Object* next = policy_.Next(*item);
        *linearTail = item;
        linearTail = &policy_.Next(*item);
        item = next;
      }
    }
    *linearTail = nullptr;

    std::vector<Object*>().swap(buckets_);
    const size_t newBucketCount = oldBucketCount * 2u;
    buckets_.assign(newBucketCount, nullptr);
    mask_ = newBucketCount - 1u;
    threshold_ = policy_.RehashThreshold(oldBucketCount,newBucketCount);

    Object* item = linearHead;
    while (item != nullptr) {
      Object* next = policy_.Next(*item);
      const size_t bucketIndex =
          static_cast<size_t>(HashLow32(*item)) & mask_;
      policy_.Next(*item) = buckets_[bucketIndex];
      buckets_[bucketIndex] = item;
      item = next;
    }
    for (Object* head : buckets_) {
      size_t chainLength = 0;
      for (Object* chainItem = head;
           chainItem != nullptr; chainItem = policy_.Next(*chainItem)) {
        ++chainLength;
      }
      maximumChainLength_ =
          (std::max)(maximumChainLength_, chainLength);
    }
    ++rehashCount_;
  }

  Policy policy_;
  std::vector<Object*> buckets_;
  size_t mask_;
  size_t threshold_;
  size_t liveCount_ = 0;
  size_t peakLiveCount_ = 0;
  uint64_t releasedCount_ = 0;
  uint64_t rehashCount_ = 0;
  size_t maximumChainLength_ = 0;
  mutable std::atomic<uint64_t> reused_{0};
  mutable std::atomic<uint64_t> collisionComparisons_{0};
  mutable std::shared_mutex mutex_;
};
} // namespace veng
