#pragma once

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <new>
#include <utility>
#include <functional>
#include <optional>
#include <unordered_map>
#include <vector>

namespace veng {

/// Interns each payload once using weak collision chains. Freed slots are reusable.
template <typename T>
class Storage {
  static constexpr size_t kPageSize = 256;

public:
  // Borrow the current pages. Synchronize capture and keep published slots
  // immutable and alive. Later appends do not invalidate these pointers.
  class ReadView {
  public:
    const T* Lookup(uint32_t index) const noexcept {
      if (index >= count_ || pages_.empty()) return nullptr;
      const auto& slot = single_ ? pages_[index][0]
                                 : pages_[index / kPageSize][index % kPageSize];
      return slot ? &*slot : nullptr;
    }

  private:
    friend class Storage;
    std::vector<const std::optional<T>*> pages_;
    size_t count_ = 0;
    bool single_ = false;
  };

  ReadView MakeReadView() const {
    ReadView view;
    view.count_ = m_items.size();
    view.single_ = m_items.PageSize() == 1;
    const auto step = m_items.PageSize();
    view.pages_.reserve(view.count_ / step + (view.count_ % step != 0));
    for (size_t base = 0; base < view.count_; base += step)
      view.pages_.push_back(&m_items[base]);
    return view;
  }

  /// Select per-slot allocation before creating any slots.
  void UseOneObjectPerAllocation(size_t allocationBytes = 0u) {
    assert(m_items.size() == 0u);
    m_items.SetPageLayout(1u, allocationBytes);
  }

  /// Reserve the expected payload count to avoid rehashing during publication.
  void Reserve(size_t expectedItems) {
    m_bucketHeads.reserve(expectedItems);
    m_nextInBucket.reserve(expectedItems);
    m_itemHashes.reserve(expectedItems);
    m_freeList.reserve(expectedItems);
    m_items.reserve(expectedItems);
  }

  /// The fixed cache requires a power-of-two bucket count.
  void UseFixedBucketInterner(size_t bucketCount, size_t expectedItems) {
    assert(m_items.size() == 0u);
    assert(bucketCount != 0u && (bucketCount & (bucketCount - 1u)) == 0u);
    m_bucketHeads.clear();
    m_fixedBucketHeads.assign(bucketCount, kInvalidSlot);
    Reserve(expectedItems);
  }

  /// Returns the existing index on a duplicate.
  uint32_t Insert(const T& item) {
    return FindOrInsert(item, [this] { return AllocateSlot(); });
  }

  // Reuse the hash from a read probe. True marks a newly allocated slot.
  std::pair<uint32_t, bool> InsertWithStatus(const T& item, size_t hash) {
    bool inserted = false;
    const auto index = FindOrInsertWithHash(item, hash, [&] {
      inserted = true;
      return AllocateSlot();
    });
    return {index, inserted};
  }

  /// allocate() runs only on a miss and must leave the dedup table unchanged.
  template <typename Allocate>
  uint32_t FindOrInsert(const T& item, Allocate&& allocate) {
    const size_t hash = std::hash<T>{}(item);
    return FindOrInsertWithHash(
        item, hash, std::forward<Allocate>(allocate));
  }

  /// Use a precomputed hash and resolve collisions by full equality.
  template <typename Allocate>
  uint32_t FindOrInsertWithHash(
      const T& item, size_t hash, Allocate&& allocate) {
    if (!m_fixedBucketHeads.empty()) {
      uint64_t& bucket =
          m_fixedBucketHeads[hash & (m_fixedBucketHeads.size() - 1u)];
      uint32_t index = static_cast<uint32_t>(bucket);
      while (index != kInvalidSlot) {
        assert(index < m_items.size());
        assert(index < m_nextInBucket.size());
        assert(index < m_itemHashes.size());
        assert(m_items[index].has_value());
        if (m_itemHashes[index] == hash &&
            m_items[index].value() == item) {
          return index;
        }
        index = m_nextInBucket[index];
      }

      T value = item;
      const uint32_t newIndex = allocate();
      if (newIndex >= m_items.size()) {
        m_nextInBucket.resize(static_cast<size_t>(newIndex) + 1u,
                              kInvalidSlot);
        m_itemHashes.resize(static_cast<size_t>(newIndex) + 1u, 0u);
        m_items.resize(static_cast<size_t>(newIndex) + 1u);
      }
      if (m_items[newIndex].has_value()) {
        UnlinkDedup(m_items[newIndex].value(), newIndex);
      } else {
        RemoveFreeSlot(newIndex);
      }
      m_items[newIndex] = std::move(value);
      m_itemHashes[newIndex] = hash;
      assert(m_nextInBucket[newIndex] == kInvalidSlot);
      m_nextInBucket[newIndex] = static_cast<uint32_t>(bucket);
      bucket = newIndex;
      return newIndex;
    }

    auto [bucket, inserted] =
        m_bucketHeads.try_emplace(hash, kInvalidSlot);
    if (!inserted) {
      uint32_t index = bucket->second;
      while (index != kInvalidSlot) {
        assert(index < m_items.size());
        assert(index < m_nextInBucket.size());
        assert(m_items[index].has_value());
        if (m_items[index].value() == item) {
          return index;
        }
        index = m_nextInBucket[index];
      }
    }

    // Copy aliased input before allocation or overwrite.
    T value = item;
    try {
      const uint32_t index = allocate();
      if (index >= m_items.size()) {
        m_nextInBucket.resize(static_cast<size_t>(index) + 1,
                              kInvalidSlot);
        m_itemHashes.resize(static_cast<size_t>(index) + 1, 0u);
        m_items.resize(static_cast<size_t>(index) + 1);
      }
      if (m_items[index].has_value()) {
        const size_t oldHash = std::hash<T>{}(m_items[index].value());
        UnlinkDedup(m_items[index].value(), index, oldHash == hash);
      } else {
        RemoveFreeSlot(index);
      }

      m_items[index] = std::move(value);
      assert(m_nextInBucket[index] == kInvalidSlot);
      m_nextInBucket[index] = bucket->second;
      bucket->second = index;
      return index;
    } catch (...) {
      if (inserted && bucket->second == kInvalidSlot) {
        m_bucketHeads.erase(bucket);
      }
      throw;
    }
  }

  /// Move the candidate into its final slot only on a miss.
  template <typename Allocate>
  uint32_t FindOrInsertWithHash(
      T&& item, size_t hash, Allocate&& allocate) {
    if (m_fixedBucketHeads.empty()) {
      return FindOrInsertWithHash(
          static_cast<const T&>(item), hash,
          std::forward<Allocate>(allocate));
    }

    uint64_t& bucket =
        m_fixedBucketHeads[hash & (m_fixedBucketHeads.size() - 1u)];
    uint32_t index = static_cast<uint32_t>(bucket);
    while (index != kInvalidSlot) {
      assert(index < m_items.size());
      assert(index < m_nextInBucket.size());
      assert(index < m_itemHashes.size());
      assert(m_items[index].has_value());
      if (m_itemHashes[index] == hash &&
          m_items[index].value() == item) {
        return index;
      }
      index = m_nextInBucket[index];
    }

    const uint32_t newIndex = allocate();
    if (newIndex >= m_items.size()) {
      m_nextInBucket.resize(static_cast<size_t>(newIndex) + 1u,
                            kInvalidSlot);
      m_itemHashes.resize(static_cast<size_t>(newIndex) + 1u, 0u);
      m_items.resize(static_cast<size_t>(newIndex) + 1u);
    }
    if (m_items[newIndex].has_value()) {
      UnlinkDedup(m_items[newIndex].value(), newIndex);
    } else {
      RemoveFreeSlot(newIndex);
    }
    m_items[newIndex] = std::move(item);
    m_itemHashes[newIndex] = hash;
    assert(m_nextInBucket[newIndex] == kInvalidSlot);
    m_nextInBucket[newIndex] = static_cast<uint32_t>(bucket);
    bucket = newIndex;
    return newIndex;
  }

  /// The flag is true only when the supplied slot is filled.
  std::pair<uint32_t, bool> FindOrPutAt(uint32_t index, const T& item) {
    if (const auto existing = Find(item)) {
      return {*existing, false};
    }
    Put(index, item);
    return {index, true};
  }

  /// Write to the slot assigned by topology.
  void Put(uint32_t index, const T& item) {
    T value = item;
    if (index >= m_items.size()) {
      m_nextInBucket.resize(static_cast<size_t>(index) + 1, kInvalidSlot);
      m_itemHashes.resize(static_cast<size_t>(index) + 1, 0u);
      m_items.resize(static_cast<size_t>(index) + 1);
    }
    if (m_items[index].has_value()) {
      UnlinkDedup(m_items[index].value(), index);
    } else {
      RemoveFreeSlot(index);
    }

    m_items[index] = std::move(value);
    LinkDedup(m_items[index].value(), index);
  }

  /// Initialize a known-unique payload in place before linking its hash.
  template <typename Initialize, typename Hash, typename... ConstructArgs>
  void EmplaceUniqueAt(uint32_t index, Initialize&& initialize,
                       Hash&& hashValue, ConstructArgs&&... constructArgs) {
    if (index >= m_items.size()) {
      m_nextInBucket.resize(static_cast<size_t>(index) + 1,
                            kInvalidSlot);
      m_itemHashes.resize(static_cast<size_t>(index) + 1, 0u);
      m_items.resize(static_cast<size_t>(index) + 1);
    }
    assert(!m_items[index].has_value());
    RemoveFreeSlot(index);
    T& value = m_items[index].emplace(
        std::forward<ConstructArgs>(constructArgs)...);
    std::forward<Initialize>(initialize)(value);
    const size_t hash = std::forward<Hash>(hashValue)(value);
    if (!m_fixedBucketHeads.empty()) {
      m_itemHashes[index] = hash;
      uint64_t& bucket =
          m_fixedBucketHeads[hash & (m_fixedBucketHeads.size() - 1u)];
      m_nextInBucket[index] = static_cast<uint32_t>(bucket);
      bucket = index;
      return;
    }
    auto [bucket, inserted] =
        m_bucketHeads.try_emplace(hash, kInvalidSlot);
    (void)inserted;
    m_nextInBucket[index] = bucket->second;
    bucket->second = index;
  }

  /// Returns nullptr for invalid or empty slots.
  const T* Lookup(uint32_t index) const {
    if (index >= m_items.size())
      return nullptr;
    return m_items[index].has_value() ? &m_items[index].value() : nullptr;
  }

  std::optional<uint32_t> Find(const T& item) const {
    return FindWithHash(item, std::hash<T>{}(item));
  }

  std::optional<uint32_t> FindWithHash(const T& item, size_t hash) const {
    if (!m_fixedBucketHeads.empty()) {
      uint32_t index = static_cast<uint32_t>(
          m_fixedBucketHeads[hash & (m_fixedBucketHeads.size() - 1u)]);
      while (index != kInvalidSlot) {
        assert(index < m_items.size());
        assert(index < m_nextInBucket.size());
        assert(index < m_itemHashes.size());
        assert(m_items[index].has_value());
        if (m_itemHashes[index] == hash &&
            m_items[index].value() == item) {
          return index;
        }
        index = m_nextInBucket[index];
      }
      return std::nullopt;
    }
    const auto bucket = m_bucketHeads.find(hash);
    if (bucket == m_bucketHeads.end()) {
      return std::nullopt;
    }

    uint32_t index = bucket->second;
    while (index != kInvalidSlot) {
      assert(index < m_items.size());
      assert(index < m_nextInBucket.size());
      assert(m_items[index].has_value());
      if (m_items[index].value() == item) {
        return index;
      }
      index = m_nextInBucket[index];
    }
    return std::nullopt;
  }

  bool Remove(uint32_t index) {
    if (index >= m_items.size() || !m_items[index].has_value())
      return false;
    UnlinkDedup(m_items[index].value(), index);
    m_items[index].reset();
    m_freeList.push_back(index);
    return true;
  }

  size_t Size() const noexcept {
    size_t count = 0;
    for (size_t i=0; i<m_items.size(); ++i) {
      if (m_items[i].has_value())
        ++count;
    }
    return count;
  }

  /// Includes recycled slots.
  size_t Capacity() const noexcept { return m_items.size(); }

  size_t FixedBucketBytes() const noexcept {
    return m_fixedBucketHeads.size() * sizeof(m_fixedBucketHeads[0]);
  }

  size_t AllocationBytesPerPage() const noexcept {
    return m_items.AllocationBytesPerPage();
  }

  void Clear() {
    m_items.clear();
    m_bucketHeads.clear();
    if (!m_fixedBucketHeads.empty()) {
      std::fill(m_fixedBucketHeads.begin(), m_fixedBucketHeads.end(),
                kInvalidSlot);
    }
    m_nextInBucket.clear();
    m_itemHashes.clear();
    m_freeList.clear();
  }

private:
  static constexpr uint32_t kInvalidSlot = UINT32_MAX;

  void LinkDedup(const T& item, uint32_t index) {
    assert(index < m_items.size());
    assert(index < m_nextInBucket.size());
    assert(m_items[index].has_value());
    assert(m_nextInBucket[index] == kInvalidSlot);

    const size_t hash = std::hash<T>{}(item);
    if (!m_fixedBucketHeads.empty()) {
      if (index >= m_itemHashes.size()) {
        m_itemHashes.resize(static_cast<size_t>(index) + 1u, 0u);
      }
      m_itemHashes[index] = hash;
      uint64_t& bucket =
          m_fixedBucketHeads[hash & (m_fixedBucketHeads.size() - 1u)];
      m_nextInBucket[index] = static_cast<uint32_t>(bucket);
      bucket = index;
      return;
    }
    const auto inserted = m_bucketHeads.emplace(hash, index);
    if (!inserted.second) {
      m_nextInBucket[index] = inserted.first->second;
      inserted.first->second = index;
    }
  }

  void UnlinkDedup(const T& item, uint32_t index,
                   bool keepEmptyBucket = false) {
    const size_t hash = std::hash<T>{}(item);
    if (!m_fixedBucketHeads.empty()) {
      uint64_t& bucket = m_fixedBucketHeads[
          hash & (m_fixedBucketHeads.size() - 1u)];
      uint32_t current = static_cast<uint32_t>(bucket);
      uint32_t previous = kInvalidSlot;
      while (current != kInvalidSlot) {
        assert(current < m_nextInBucket.size());
        if (current == index) {
          if (previous == kInvalidSlot) {
            bucket = m_nextInBucket[current];
          } else {
            m_nextInBucket[previous] = m_nextInBucket[current];
          }
          m_nextInBucket[current] = kInvalidSlot;
          return;
        }
        previous = current;
        current = m_nextInBucket[current];
      }
      assert(false && "Storage fixed interner lost a live slot");
      return;
    }
    auto bucket = m_bucketHeads.find(hash);
    assert(bucket != m_bucketHeads.end());
    if (bucket == m_bucketHeads.end()) {
      return;
    }

    uint32_t* link = &bucket->second;
    while (*link != kInvalidSlot) {
      const uint32_t current = *link;
      assert(current < m_nextInBucket.size());
      if (current == index) {
        *link = m_nextInBucket[current];
        m_nextInBucket[current] = kInvalidSlot;
        if (bucket->second == kInvalidSlot && !keepEmptyBucket) {
          m_bucketHeads.erase(bucket);
        }
        return;
      }
      link = &m_nextInBucket[current];
    }
    assert(false && "Storage weak interner lost a live slot");
  }

  void RemoveFreeSlot(uint32_t index) {
    for (auto it = m_freeList.begin(); it != m_freeList.end(); ++it) {
      if (*it == index) {
        m_freeList.erase(it);
        return;
      }
    }
  }

  uint32_t AllocateSlot() {
    if (!m_freeList.empty()) {
      uint32_t idx = m_freeList.back();
      m_freeList.pop_back();
      assert(idx < m_nextInBucket.size());
      assert(m_nextInBucket[idx] == kInvalidSlot);
      return idx;
    }
    uint32_t idx = static_cast<uint32_t>(m_items.size());
    m_nextInBucket.push_back(kInvalidSlot);
    m_itemHashes.push_back(0u);
    try {
      m_items.emplace_back();
    } catch (...) {
      m_nextInBucket.pop_back();
      m_itemHashes.pop_back();
      throw;
    }
    return idx;
  }

  // Segmented growth keeps existing payload addresses stable.
  class Slots {
    using Optional = std::optional<T>;

    class Page {
     public:
      Page(size_t slotCount, size_t allocationBytes)
          : slotCount_(slotCount) {
        static_assert(alignof(Optional) <= alignof(std::max_align_t));
        const size_t required = slotCount * sizeof(Optional);
        const size_t bytes = std::max(required, allocationBytes);
        memory_ = ::operator new(bytes);
        slots_ = static_cast<Optional*>(memory_);
        size_t constructed = 0;
        try {
          for (; constructed < slotCount_; ++constructed) {
            ::new (static_cast<void*>(slots_ + constructed)) Optional();
          }
        } catch (...) {
          while (constructed != 0u) slots_[--constructed].~Optional();
          ::operator delete(memory_);
          throw;
        }
      }
      ~Page() { Reset(); }
      Page(const Page&) = delete;
      Page& operator=(const Page&) = delete;
      Page(Page&& other) noexcept
          : memory_(std::exchange(other.memory_, nullptr)),
            slots_(std::exchange(other.slots_, nullptr)),
            slotCount_(std::exchange(other.slotCount_, 0u)) {}
      Page& operator=(Page&& other) noexcept {
        if (this != &other) {
          Reset();
          memory_ = std::exchange(other.memory_, nullptr);
          slots_ = std::exchange(other.slots_, nullptr);
          slotCount_ = std::exchange(other.slotCount_, 0u);
        }
        return *this;
      }
      Optional& operator[](size_t index) { return slots_[index]; }
      const Optional& operator[](size_t index) const {
        return slots_[index];
      }

     private:
      void Reset() noexcept {
        if (slots_ == nullptr) return;
        for (size_t i = slotCount_; i != 0u; --i) {
          slots_[i - 1u].~Optional();
        }
        ::operator delete(memory_);
        memory_ = nullptr;
        slots_ = nullptr;
        slotCount_ = 0u;
      }
      void* memory_ = nullptr;
      Optional* slots_ = nullptr;
      size_t slotCount_ = 0u;
    };

   public:
    Slots() = default;
    Slots(Slots&& other) noexcept
        : pages_(std::move(other.pages_)),
          count_(std::exchange(other.count_,0)),
          pageSize_(other.pageSize_),
          allocationBytes_(other.allocationBytes_) {}
    Slots& operator=(Slots&& other) noexcept {
      if (this != &other) {
        pages_=std::move(other.pages_);
        count_=std::exchange(other.count_,0);
        pageSize_=other.pageSize_;
        allocationBytes_=other.allocationBytes_;
      }
      return *this;
    }
    Slots(const Slots& other) {
      pageSize_ = other.pageSize_;
      allocationBytes_ = other.allocationBytes_;
      resize(other.size());
      for (size_t i=0; i<count_; ++i) (*this)[i]=other[i];
    }
    Slots& operator=(const Slots& other) {
      if (this != &other) {
        Slots copy(other);
        pages_.swap(copy.pages_);
        std::swap(count_,copy.count_);
        std::swap(pageSize_,copy.pageSize_);
        std::swap(allocationBytes_,copy.allocationBytes_);
      }
      return *this;
    }
    size_t size() const { return count_; }
    size_t PageSize() const noexcept { return pageSize_; }
    std::optional<T>& operator[](size_t i) { return pages_[i/pageSize_][i%pageSize_]; }
    const std::optional<T>& operator[](size_t i) const { return pages_[i/pageSize_][i%pageSize_]; }
    void emplace_back() {
      if (count_%pageSize_ == 0)
        pages_.emplace_back(pageSize_, allocationBytes_);
      ++count_;
    }
    void resize(size_t count) {
      assert(count >= count_); // Only Clear releases slots.
      while (count_ < count) emplace_back();
    }
    void reserve(size_t count) {
      pages_.reserve((count + pageSize_ - 1u) / pageSize_);
    }
    void clear() { pages_.clear(); count_=0; }
    void SetPageLayout(size_t pageSize, size_t allocationBytes) {
      assert(count_ == 0u);
      assert(pageSize != 0u);
      assert(allocationBytes == 0u ||
             allocationBytes >= pageSize * sizeof(Optional));
      pageSize_ = pageSize;
      allocationBytes_ = allocationBytes;
    }
    size_t AllocationBytesPerPage() const noexcept {
      return allocationBytes_ == 0u
                 ? pageSize_ * sizeof(Optional)
                 : allocationBytes_;
    }
   private:
    std::vector<Page> pages_;
    size_t count_=0;
    size_t pageSize_=kPageSize;
    size_t allocationBytes_=0u;
  };
  Slots m_items;
  std::unordered_map<size_t, uint32_t> m_bucketHeads;
  // Match the native 0x4000 pointer-sized buckets. Handles use the low 32 bits.
  std::vector<uint64_t> m_fixedBucketHeads;
  std::vector<uint32_t> m_nextInBucket;
  std::vector<size_t> m_itemHashes;
  std::vector<uint32_t> m_freeList;
};

}  // namespace veng
