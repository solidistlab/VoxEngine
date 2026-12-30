#pragma once

#include <cstddef>
#include <functional>
#include <unordered_map>
#include <utility>

namespace veng {

/// Unsynchronized cache. Clears at the entry limit. Zero disables caching.
/// Include all varying inputs in the key.
template <typename Key, typename Value, typename Hash = std::hash<Key>>
class OperationCache {
 public:
  explicit OperationCache(std::size_t capacity = 65536) : capacity_(capacity) {}
  OperationCache(std::size_t capacity, const Hash& hash)
      : capacity_(capacity), entries_(0, hash) {}

  const Value* Find(const Key& key) const {
    const auto found = entries_.find(key);
    return found == entries_.end() ? nullptr : &found->second;
  }
  void Insert(const Key& key, const Value& value) {
    if (capacity_ == 0) return;
    const auto found = entries_.find(key);
    if (found != entries_.end()) {
      found->second = value;
      return;
    }
    if (entries_.size() >= capacity_) entries_.clear();
    entries_.emplace(key, value);
  }
  void Clear() { entries_.clear(); }
  std::size_t Size() const noexcept { return entries_.size(); }
  std::size_t Capacity() const noexcept { return capacity_; }

 private:
  std::size_t capacity_;
  std::unordered_map<Key, Value, Hash> entries_;
};

}  // namespace veng
